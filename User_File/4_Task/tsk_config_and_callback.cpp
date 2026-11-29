/**
 * @file tsk_config_and_callback.cpp
 * @author yssickjgd (1345578933@qq.com)
 * @brief 双M2006差速底盘控制、50Hz双舵机、MaixCAM串口协议与比赛任务调度
 *
 * 上电顺序为 main() -> Task_Init() -> FreeRTOS 启动三个任务。
 * controlTask 每 1 ms 汇总电池、轮速、姿态和 MaixCAM 结果，再决定舵机位置和轮端扭矩。
 * imuTask 每 1 ms 更新航向，statusTask 每 10 ms 刷灯并处理串口恢复，每 5 轮尝试发送遥测。
 * UART、CAN 和 ADC 回调从中断入口提供字节与传感器数据，具体的车辆动作在控制任务中决定。
 * @version 0.2
 * @date 2023-08-29 0.1 23赛季定稿
 * @date 2023-01-17 1.1 调试到机器人层
 *
 * @copyright USTC-RoboWalker (c) 2023-2024
 *
 */

/* Includes ------------------------------------------------------------------*/

#include "tsk_config_and_callback.h"  // 引入本模块对外声明，供编译器核对任务入口。
#include "cmsis_os2.h"  // 引入 CMSIS-RTOS2 的 tick 和任务延时接口。

#include "1_Middleware/Driver/CAN/drv_can.h"  // 引入 CAN 接收注册、指令发送和总线状态接口。
#include "1_Middleware/Driver/UART/drv_uart.h"  // 引入 USART DMA 接收、发送及故障恢复接口。
#include "1_Middleware/Driver/WDG/drv_wdg.h"  // 引入独立看门狗喂狗接口。
#include "1_Middleware/Protocol/rescue_protocol.h"  // 引入 MaixCAM 串口消息和编解码接口。
#include "1_Middleware/System/Timestamp/sys_timestamp.h"  // 引入 TIM5 时间戳模块。
#include "2_Device/BSP/Buzzer/bsp_buzzer.h"  // 引入蜂鸣器初始化及音量控制接口。
#include "2_Device/BSP/Power/bsp_power.h"  // 引入板载供电开关和 ADC 电压换算接口。
#include "2_Device/BSP/WS2812/bsp_ws2812.h"  // 引入 WS2812 灯带刷新接口。
#include "2_Device/Battery/dvc_battery.h"  // 引入电池采样、超时和欠压状态接口。
#include "2_Device/IMU/BMI088/dvc_bmi088.h"  // 引入 BMI088 初始化、姿态与采样接口。
#include "2_Device/Motor/Motor_DJI/dvc_motor_dji.h"  // 引入 M2006 所用的 C610 驱动。
#include "2_Device/Remote/dvc_sbus.h"  // 引入 UART5 的 SBUS 遥控器驱动。
#include "2_Device/Servo/dvc_servo.h"  // 引入两路 PWM 舵机控制接口。
#include "3_Robot/Drive/chassis_drive.h"  // 引入比赛用差速底盘控制器。
#include "3_Robot/Drive/straight_drive.h"  // 引入台架定距直行控制器。
#include "3_Robot/Mission/remote_drive.h"  // 将 SBUS 输入转换为底盘动作。
#include "3_Robot/Mission/rescue_mission.h"  // 引入救援比赛状态机。

#include <algorithm>  // 提供限幅和最小值等算法。
#include <array>  // 提供左右轮使用的定长数组。
#include <cmath>  // 提供绝对值、有限值检查和舍入函数。

/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

// 全局初始化完成标志位
bool init_finished = false;  // 上电初始化完成后置位，供中断入口判断。

// 右轮接CAN1、ID为1，左轮接CAN2、ID为2。
// 数组按右轮、左轮排列，分别匹配 CAN1 上的 0x201 和 CAN2 上的 0x202。
static const Enum_Motor_DJI_ID M2006_ID[2] = {Motor_DJI_ID_0x201, Motor_DJI_ID_0x202};
// 车体前进时，右轮用负转速，左轮用正转速。
static const float M2006_Direction[2] = {-1.0f, 1.0f};  // 将两台镜像安装的电机统一为车体前进为正。
// 设置输出轴轮速上限，单位 rpm。
static const float M2006_Forward_Rpm = 50.0f; // 原装36:1减速箱输出轴转速
static const float M2006_Acceleration_Rpm_Per_S = 50.0f;  // 设置直行速度斜坡，单位 rpm/s。
// C610驱动的扭矩输入为输出轴 Nm。0.9 Nm 约对应 5 A 电流指令。
static const float M2006_Torque_Limit = 0.9f;  // 限制车轮输出轴的指令扭矩，单位 N·m。
static const uint32_t M2006_Feedback_Timeout_Ms = 100U;  // 电机反馈满 100 ms 未更新时视为超时。
static Class_Motor_DJI_C610 M2006[2];  // 分别保存右轮和左轮的电调控制、反馈对象。
// CAN 接收回调更新这三组数据。首帧前 Received 为 false，时间戳用于 100 ms 超时，
// Seq 每收到一帧有效反馈就递增，供停车后检查左右轮是否都回报了新数据。
static volatile uint32_t M2006_Last_Feedback_Ms[2] = {};  // 保存每侧最后一帧有效 CAN 反馈的 HAL 毫秒时间。
static volatile bool M2006_Feedback_Received[2] = {};  // 区分从未收到反馈和已收到时间戳为零的反馈。
static volatile uint32_t M2006_Feedback_Seq[2] = {};  // 按侧累计有效反馈帧，供停稳检查识别新样本。

// 驱动轮直径（mm）。0 表示未配置，禁止起步。
static constexpr float Drive_Wheel_Diameter_Mm = 58.0f;  // 记录实物驱动轮直径，单位毫米。
// 实测约 0.90 m，编码器估算约 1.00 m。
static constexpr float Drive_Odometry_Scale = 0.90f;  // 用实测距离与编码器估计之比修正里程。
static constexpr float Drive_Target_Distance_M = 1.0f;  // 定义台架模式的前进距离，单位米。
// 履带等效轮距（m），含滑移裕量，实车需在定角转向台架标定。
static constexpr float Drive_Effective_Track_Width_M = 0.22f;  // 设置差速模型的履带等效轮距，单位米。
// 姿态模块以传感器 Z 轴为航向轴，主控板须水平安装。俯视左转为正。
static constexpr float Drive_Yaw_Sign = 1.0f;  // 将 IMU 航向投影到车体约定，左转为正。
// 将毫米直径换成米制半径并乘里程修正系数。
static constexpr float Drive_Wheel_Radius_M = Drive_Wheel_Diameter_Mm * 0.0005f * Drive_Odometry_Scale;

// 台架直行和比赛底盘共用轮径、最高轮速及扭矩限制。台架控制器把目标设为 1 m。
// 两个控制器都按 [右轮, 左轮] 排列，内部用“车辆前进为正”的方向约定。
static const Struct_Straight_Drive_Config Straight_Drive_Config = {  // 组装台架直行控制器的参数。
    Drive_Wheel_Radius_M,  // 用修正后的轮半径把轮转角换成里程。
    Drive_Target_Distance_M,  // 设定这一趟直行的目标距离。
    M2006_Forward_Rpm * BASIC_MATH_RPM_TO_RADPS,  // 把最高轮速从 rpm 转成 rad/s。
    M2006_Acceleration_Rpm_Per_S * BASIC_MATH_RPM_TO_RADPS,  // 把速度变化率从 rpm/s 转成 rad/s²。
    M2006_Torque_Limit,  // 限制直行控制器给出的轮端扭矩。
};
// 左右轮 b0 可根据各自实测的扭矩和加速度分别调整。
// 构造台架控制器，两侧轮速环模型系数初值都为 40。
static Class_Straight_Drive Straight_Drive(Straight_Drive_Config, 40.0f, 40.0f);

// 比赛控制额外需要等效轮距和堵转条件。末三项依次是扭矩比例、低速阈值（rad/s）和判定时长（ms）。
static const Struct_Chassis_Config Chassis_Drive_Config = {  // 组装比赛底盘的速度、扭矩与堵转限制。
    Drive_Wheel_Radius_M,  // 设置里程计算使用的轮半径。
    Drive_Effective_Track_Width_M,  // 设置线速度和角速度分配使用的等效轮距。
    M2006_Forward_Rpm * BASIC_MATH_RPM_TO_RADPS,  // 设置比赛底盘的最大轮速，单位 rad/s。
    60.0f * BASIC_MATH_RPM_TO_RADPS,  // 将比赛轮速斜坡 60 rpm/s 换算成 rad/s²。
    M2006_Torque_Limit,  // 设置比赛轮速环的扭矩上限。
    0.78f,  // 用扭矩上限的 78% 作为堵转判断中的高扭矩条件。
    0.35f,  // 使用 0.35 rad/s 作为堵转判断的低轮速门槛。
    600U,  // 堵转条件累计到 600 ms 时置位。
};
// 构造比赛底盘控制器，两侧使用同一初始模型系数。
static Class_Chassis_Drive Chassis_Drive(Chassis_Drive_Config, 40.0f, 40.0f);

// 两个 50 Hz 三线 PWM 舵机参数（上车前须台架标定 endpoints，禁止顶机械限位）：
// - Gate_Servo  : PE9 / TIM1_CH1 (右侧可动倒L杆：抬起开框 / 放下闭框)
// - Pitch_Servo : PA0 / TIM2_CH1 (MaixCAM 单轴俯仰：平视远视 / 低头近视)
static constexpr uint16_t Gate_Open_Us = 1600U;  // 开杆位和上电初始位，按 270° 舵机标称行程换算为约 80°。
static constexpr uint16_t Gate_Closed_Us = 1900U;  // 定义放下倒 L 杆时的脉宽。
static constexpr uint16_t Pitch_Far_Us = 1950U;  // CH3 读数 1800 时实测平视。
static constexpr uint16_t Pitch_Near_Us = 1500U;  // 暂用 CH3 低端的脉宽作为近视位。
// 每组参数依次为最小、最大、初始脉宽（µs），变化速度（µs/s），以及到目标后的稳定等待（ms）。
// 到位标志来自脉宽更新和计时，三线 PWM 舵机的实际角度需机械标定。
// 配置倒 L 杆，默认开杆，脉宽调整后预留 120 ms。
static const Struct_Servo_Config Gate_Servo_Config = {900U, 2100U, Gate_Open_Us, 2000.0f, 120U};
// 配置相机俯仰，默认远视，脉宽调整后预留 150 ms。
static const Struct_Servo_Config Pitch_Servo_Config = {900U, 2100U, Pitch_Far_Us, 1800.0f, 150U};
static Class_PWM_Servo Gate_Servo;  // 管理 TIM1 上倒 L 杆的 PWM 通道。
static Class_PWM_Servo Pitch_Servo;  // 管理 TIM2 上相机俯仰的 PWM 通道。
static bool Servos_Started = false;  // 记录两路舵机是否已成功启动。
static bool Servos_Fault_Latched = false;  // 电池故障或舵机启动失败后保持故障标志。

// 舵机与 MaixCAM 推荐由外接独立 5V BEC 供电；板载 PC15 (2A 整轨) 默认不开启。
static constexpr bool Board_Enable_DC5_Rail = false;  // 板载受控 5 V 默认关闭，舵机和相机可由外接电源供电。

// 状态机保存比赛进度。串口解析器交付完整协议帧，状态机再决定是否采用其中的视觉结果或配置。
static constexpr Struct_Mission_Config Rescue_Mission_Config = [] {
    Struct_Mission_Config config{};  // 加载默认比赛和台架参数。
    config.bench_square = true;  // 台架调车使用四段 1 米直行和四次原地右转。
    return config;  // 将配置交给下方的任务状态机。
}();
static Class_Rescue_Mission Rescue_Mission(Rescue_Mission_Config);  // 保存任务阶段、货物数量和视觉确认进度。
static Class_Remote_Drive Remote_Drive;  // 由控制任务更新遥控使能与底盘交接状态。
static Class_Rescue_Protocol_Parser Vision_Parser;  // 保存串口字节流解析到一半的协议状态。

// 单生产者（USART1 DMA-Idle 中断）/ 单消费者（controlTask）无锁字节环缓冲。
static constexpr uint16_t Vision_Rx_Ring_Size = 256U;  // 设置 UART 接收环形缓冲的总槽数。
static uint8_t Vision_Rx_Ring[Vision_Rx_Ring_Size] = {};  // 预分配字节缓冲，无需在接收回调里申请内存。
// Head 指向下一个写入位置，由 UART 回调发布。Tail 指向下一个待解析位置，由控制任务发布。
// 下一写入位置等于 Tail 时视为缓冲已满，保留一个空槽以区分满和空。
static volatile uint16_t Vision_Rx_Head = 0U;  // 接收中断把此写指针推进到下一空位。
static volatile uint16_t Vision_Rx_Tail = 0U;  // 控制任务把此读指针推进到下一待读位置。
static volatile uint32_t Vision_Rx_Overflow_Count = 0U;  // 累计环形缓冲放不下而丢弃的字节。
static uint32_t Last_Vision_Rx_Overflow_Count = 0U;  // 记录控制任务上次处理过的丢字节计数。
static uint32_t Last_Uart_Rx_Epoch = 0U;  // 保存上次处理的 UART 接收代次，便于识别 DMA 重启。
static bool Vision_Rx_Was_Healthy = true;  // 用于识别接收从异常恢复为健康的边界。
// Event_Seq 记录已发生的故障，Reported_Seq 记录已成功发给 MaixCAM 的故障序号。
// 控制任务给遥测快照附上序号，状态任务发送时再复制到 In_Flight，供回调确认这一帧。
static volatile uint32_t Uart_Rx_Fault_Event_Seq = 0U;  // UART 接收故障时递增，供状态任务上报。
static volatile uint32_t Uart_Rx_Fault_Reported_Seq = 0U;  // 记录最近一帧成功发送的 UART 故障序号。
static volatile uint32_t Telemetry_Snapshot_Rx_Seq = 0U;  // 保存生成本次遥测快照时的 UART 故障序号。
static volatile uint32_t Can_Tx_Fault_Event_Seq = 0U;  // CAN 发送故障时递增，供状态任务上报。
static volatile uint32_t Can_Tx_Fault_Reported_Seq = 0U;  // 记录最近一帧成功发送的 CAN 故障序号。
static volatile uint32_t Telemetry_Snapshot_Can_Seq = 0U;  // 保存生成本次遥测快照时的 CAN 故障序号。
static volatile bool Telemetry_Tx_In_Flight = false;  // 标记遥测数据是否已经交给 UART DMA。
static volatile bool Telemetry_Tx_Ack_Rx = false;  // 标记本次在途帧是否携带 UART 接收告警。
static volatile bool Telemetry_Tx_Ack_Can = false;  // 标记本次在途帧是否携带 CAN 发送告警。
static volatile uint32_t Telemetry_Tx_In_Flight_Rx_Seq = 0U;  // 保存本次在途帧携带的 UART 故障序号。
static volatile uint32_t Telemetry_Tx_In_Flight_Can_Seq = 0U;  // 保存本次在途帧携带的 CAN 故障序号。
// 停稳检查跟踪两条 CAN 总线各自的零扭矩请求。Armed 表示已记住发送缓冲，
// Occurred 表示该请求已实际发出。等接收 FIFO 的积压处理完，再以之后的新反馈确认双轮停稳。
static bool Standstill_Zero_Tx_Armed[2] = {};  // 按 CAN 通道标记是否已开始跟踪零扭矩帧。
static uint32_t Standstill_Zero_Tx_Buffer[2] = {};  // 保存正在跟踪的零扭矩帧的硬件缓冲位。
static bool Standstill_Zero_Tx_Occurred[2] = {};  // 记录指定的零扭矩帧是否实际发出。

// 只用连续有效的两轮转角和 IMU 航向计算本周期移动量，供状态机检查进展与可倒退距离。
static bool Drive_Prev_Odom_Valid = false;  // 标记上轮的编码器和航向是否可以用于计算增量。
static std::array<float, 2> Drive_Prev_Angle = {};  // 保存上轮双轮累计转角，单位弧度。
static float Drive_Prev_Heading_Rad = 0.0f;  // 保存上轮车体累计航向，单位弧度。

// imuTask 成组写入，controlTask 在临界区内读取。航向用弧度，角速度用 rad/s，采样时间用毫秒。
static volatile bool Attitude_Valid = false;  // 标记 IMU 最新一次更新能否用于控制。
static volatile bool Imu_Quiet = false;  // 保存三轴角速度是否都低于静止阈值。
static volatile float Heading_Rad = 0.0f;  // 保存车体的跨圈累计航向，单位弧度。
static volatile float Yaw_Rate_Rad_S = 0.0f;  // 保存车体绕竖轴的角速度，单位 rad/s。
static volatile uint32_t Attitude_Sample_Ms = 0U;  // 保存最近一次有效姿态发布的 HAL 毫秒时间。

// ADC 回调更新电池测量与故障，控制任务据此更新供电、运动条件和电量灯色。
static Class_Battery Battery;  // 保存电池电压、采样时间和故障锁存状态。
static volatile uint8_t Battery_LED_Green = 0U;  // 保存电量灯色的绿色亮度分量。

// 控制任务发布灯色与遥测。状态任务负责读取快照和实际输出。
// Telemetry_Tx_Buffer 在 DMA 完成前持续有效，串口忙时保留正在发送的内容。
static Struct_WS2812_Color Status_LED_Color = {255U, 0U, 0U};  // 灯色初始为红，等待首轮有效采样和控制结果。
static Struct_Rescue_Telemetry Telemetry_Snapshot = {};  // 保存控制任务生成的最近一份整车遥测。
static uint8_t Telemetry_Tx_Seq = 0U;  // 为发往 MaixCAM 的遥测帧分配 8 位序号。
static uint8_t Telemetry_Tx_Buffer[RESCUE_PROTO_MAX_FRAME] = {};  // 预分配一帧 UART DMA 可持续读取的发送空间。

/* Private function declarations ---------------------------------------------*/

/**
 * @brief 把 ADC1 DMA 刚填满的半段缓冲换算为电池电压。
 * @param offset 半段的起始下标，半传输回调用 0，全传输回调用 ADC_BUFFER_SIZE / 2。
 * @details 在 ADC 回调中运行。电池对象记录采样时间和故障状态，控制任务据此管理供电。
 */
static void Battery_Process_Samples(uint16_t offset)  // 由 ADC DMA 半满或全满回调调用，参数是可读半段的起始下标。
{
    // DMA写另一半缓冲区时，平均已完成的64次采样，抑制电压与灯色抖动。
    const volatile uint16_t *samples = ADC1_Manage_Object.ADC_Data;  // 取得 ADC1 原始采样缓冲的只读指针。
    uint32_t sum = 0;  // 从零开始累计选中半段的 ADC 计数。
    for (uint16_t i = offset; i < offset + ADC_BUFFER_SIZE / 2; i++)  // 遍历 DMA 已填好的半段，另一半可继续采样。
    {
        const uint16_t sample = samples[i];  // 读取这一项的 16 位 ADC 计数。
        if (sample == 65535U)  // 满量程表示当前电压读数不可信。
        {
            // ADC已饱和，无法可信地判断电池电压。
            Battery.Stop();  // 把采样异常交给电池保护锁存。
        }
        sum += sample;  // 将当前计数累加到半段总和。
    }
    const float average = (float)sum / (ADC_BUFFER_SIZE / 2);  // 求这半段的平均 ADC 计数以减小抖动。
    // 将平均计数换算为电池包电压并记录采样时刻。
    Battery.Update(BSP_Power.Convert_ADC_To_Voltage(average), HAL_GetTick());
}

/**
 * @brief 处理一路 CAN 上符合格式和 ID 的 C610 反馈。
 * @param motor_index 0 对应 CAN1 右轮，1 对应 CAN2 左轮。
 * @param header 收到的 CAN 帧头，用于筛选目标电调的 8 字节反馈帧。
 * @details 在接收中断中更新轮角度、轮速、时间戳和反馈序号。
 * 控制任务用时间戳判断反馈是否超时，用序号区分停车命令前后的样本。
 */
// 统一处理某一侧的电调反馈，通道号由对应回调给出。
static void M2006_RxCallback(uint8_t motor_index, const FDCAN_RxHeaderTypeDef &header)
{
    if (header.IdType != FDCAN_STANDARD_ID || header.RxFrameType != FDCAN_DATA_FRAME ||  // 只接受标准标识符的数据帧。
        // 要求使用经典 CAN，且负载长度为 8 字节。
        header.FDFormat != FDCAN_CLASSIC_CAN || header.DataLength != FDCAN_DLC_BYTES_8 ||
        header.Identifier != 0x200U + M2006_ID[motor_index])  // 校验报文 ID 确实属于当前电调。
    {
        return;  // 帧格式或 ID 不匹配时忽略，保留上次有效反馈。
    }

    // 驱动直接读取各自CAN管理对象中的Rx_Buffer。
    M2006[motor_index].CAN_RxCpltCallback();  // 让 C610 驱动从当前 CAN 接收缓冲解析轮角与轮速。
    M2006_Last_Feedback_Ms[motor_index] = HAL_GetTick();  // 将最后有效反馈时间更新为当前 HAL 毫秒 tick。
    M2006_Feedback_Received[motor_index] = true;  // 标记本侧已有至少一帧有效反馈。
    M2006_Feedback_Seq[motor_index] = M2006_Feedback_Seq[motor_index] + 1U;  // 递增本侧反馈序号，供停稳分辨新旧反馈。
}

// CAN1 接收中断入口，复用通用解码函数处理右轮反馈。
static void M2006_CAN1_RxCallback(FDCAN_RxHeaderTypeDef &header, uint8_t *)  // CAN1 接收入口只向通用处理函数传递帧头。
{
    M2006_RxCallback(0, header);  // 索引 0 对应接在 CAN1 的右轮。
}

// CAN2 接收中断入口，复用通用解码函数处理左轮反馈。
static void M2006_CAN2_RxCallback(FDCAN_RxHeaderTypeDef &header, uint8_t *)  // CAN2 接收入口沿用同一套反馈检查。
{
    M2006_RxCallback(1, header);  // 索引 1 对应接在 CAN2 的左轮。
}

/**
 * @brief 在 USART1 DMA 接收回调中把新字节放入环形缓冲。
 * @param buffer 本次接收的数据起始地址。
 * @param length 本次接收的字节数，缓冲放不下的部分计入溢出。
 * @details 写完数据后发布写入下标，随后由 controlTask 解析协议和更新救援状态机。
 */
static void Vision_Uart_RxCallback(uint8_t *buffer, uint16_t length)  // USART1 的接收回调拿到一批 DMA 收到的字节。
{
    if (buffer == nullptr || length == 0U)  // 指针为空或没有字节时本次无需搬运。
    {
        return;  // 直接退出，不改变环形缓冲或解析状态。
    }
    uint16_t head = Vision_Rx_Head;  // 把接收中断专用的写指针取到局部变量。
    const uint16_t tail = Vision_Rx_Tail;  // 保存本次搬运时看到的读指针，作为满缓冲边界。
    for (uint16_t i = 0U; i < length; ++i)  // 顺序处理当前这一批 UART 字节。
    {
        // 计算下一写入位置，到数组尾部后回到起点。
        const uint16_t next = static_cast<uint16_t>((head + 1U) % Vision_Rx_Ring_Size);
        if (next == tail)  // 下一位置撞到读指针时，环形缓冲没有空槽。
        {
            // 缓冲区满时丢弃剩余字节并累计溢出计数，由协议层重同步和超时保护兜底。
            // 把本次还未写入的所有字节计入溢出。
            Vision_Rx_Overflow_Count = Vision_Rx_Overflow_Count + static_cast<uint32_t>(length - i);
            break;  // 缓冲已满，结束这一批字节的搬运。
        }
        Vision_Rx_Ring[head] = buffer[i];  // 先在当前空位写入字节。
        head = next;  // 推进本次回调的局部写指针。
    }
    // 先让缓冲区中的字节可见，再更新 Head，避免任务先读到新下标。
    __DMB();  // 执行内存屏障，让数据写入先于写指针发布。
    Vision_Rx_Head = head;  // 发布新写指针，控制任务由此看到可读范围。
}

// 每个控制周期采样一次低有效的 USER KEY。电平稳定 25 ms 后，只在按下沿返回 true。
static bool Drive_Button_Pressed(uint32_t now_ms)  // 用每轮传入的毫秒时刻对实体键消抖。
{
    // 上电时按住按键，必须先松开再按才能起步。
    static bool stable_pressed = true;  // 已确认电平初始按“按住”处理，避免上电误触发。
    static bool previous_raw = true;  // 保存上一轮读到的原始电平，用来检测边沿。
    static uint32_t changed_ms = 0;  // 保存原始电平最近一次变化的毫秒时间。
    // 按键为低有效，GPIO 读到 RESET 表示按下。
    const bool raw_pressed = HAL_GPIO_ReadPin(KEY__INPUT_GPIO_Port, KEY__INPUT_Pin) == GPIO_PIN_RESET;
    if (raw_pressed != previous_raw)  // 原始电平变化时重新开始消抖计时。
    {
        previous_raw = raw_pressed;  // 记住新原始电平供下一轮对比。
        changed_ms = now_ms;  // 从本轮时刻重新计算 25 ms 稳定时间。
    }
    // 电平与上次确认一致时无需产生事件。新电平先持续 25 ms，松开只更新状态。
    if (raw_pressed == stable_pressed || now_ms - changed_ms < 25U)  // 电平与稳定状态相同，或新电平还未稳定到 25 ms。
    {
        return false;  // 本轮没有确认新的按下事件。
    }
    stable_pressed = raw_pressed;  // 把已经稳定的新电平变成正式按键状态。
    return stable_pressed;  // 从松开切到按下才返回 true，松开用于准备下次按键。
}

// 检查上一条电调指令是否仍在发送队列。若仍待发，先尝试撤销并让本轮跳过投递。
static bool Drive_Tx_Ready(FDCAN_HandleTypeDef &can)  // 检查指定 CAN 通道是否可接收下一条电机命令。
{
    // 只保留一帧待发电流指令，避免断线时自动重发积压旧扭矩。
    const uint32_t previous = HAL_FDCAN_GetLatestTxFifoQRequestBuffer(&can);  // 查到上次申请发送使用的硬件缓冲位。
    if (!HAL_FDCAN_IsTxBufferMessagePending(&can, previous))  // 上一条指令已经退出待发状态时，可以投递新的。
    {
        return true;  // 向调用者报告当前可以申请发送。
    }
    HAL_FDCAN_AbortTxRequest(&can, previous);  // 请求撤销积压的上一条电机指令。
    return false;  // 本轮跳过这条总线，避免叠加新的扭矩指令。
}

// 首次满足硬件发车条件时响 100 ms，状态机拒绝比赛发车时提示 220 ms。
// 通过后续控制周期检查时间关闭蜂鸣器，鸣响期间控制循环继续运行。
// 根据硬件就绪和发车拒绝状态，在控制循环内更新蜂鸣器。
static void Drive_Notify_Buzzer(bool can_start, bool reject_cue, uint32_t now_ms)
{
    static bool notified_ready = false;  // 记住是否已经播放过上电后的就绪提示。
    static bool sounding = false;  // 记录蜂鸣器当前是否处于定时鸣响阶段。
    static uint32_t started_ms = 0U;  // 保存这次声音开始的毫秒时间。
    static uint32_t duration_ms = 0U;  // 保存本次声音应该持续多少毫秒。

    if (!notified_ready && can_start)  // 第一次具备硬件发车条件时触发就绪短鸣。
    {
        notified_ready = true;  // 记下已提示，后续相同就绪状态不会重复鸣响。
        sounding = true;  // 进入定时鸣响状态。
        started_ms = now_ms;  // 记录短鸣的起点。
        duration_ms = 100U;  // 将就绪短鸣设置为 100 ms。
        BSP_Buzzer.Set_Loudness(0.25f);  // 将蜂鸣器输出设为 0.25。
    }
    else if (reject_cue && !sounding)  // 状态机拒绝发车且当前没在响时，开始拒绝提示。
    {
        sounding = true;  // 开启这次拒绝提示的定时状态。
        started_ms = now_ms;  // 从当前毫秒时刻开始计时。
        duration_ms = 220U;  // 将拒绝提示设置为 220 ms，和就绪短鸣区分。
        BSP_Buzzer.Set_Loudness(0.25f);  // 使用同样的输出强度播放拒绝提示。
    }
    else if (sounding && (uint32_t)(now_ms - started_ms) >= duration_ms)  // 到达已设置的时长时结束鸣响。
    {
        sounding = false;  // 清除当前正在鸣响的标记。
        BSP_Buzzer.Set_Loudness(0.0f);  // 将蜂鸣器驱动输出置零。
    }
}

// 输出 HAL 接收健康状态、永久故障标志、恢复代次和累计丢失字节数。
// 返回值表示串口当前可接收，调用方还要与开始解析时保存的代次和计数比对。
// 读取接收端的四项状态，调用者在关中断区内使用。
static bool Vision_Sample_Rx_State(bool &healthy, bool &fault_latched, uint32_t &epoch, uint32_t &overflow_count)
{
    // epoch 在串口接收重启后变化，overflow_count 在环形缓冲写不下时增长。
    // 调用方先关中断，用这两个值判断正在解码的字节是否仍属于当前一次连续接收。
    epoch = UART_Get_Rx_Epoch(&huart1);  // 记录接收恢复代次，用于发现 DMA 是否换过一轮。
    overflow_count = Vision_Rx_Overflow_Count;  // 读取接收环形缓冲累计丢字节数。
    healthy = UART_Is_Rx_Healthy(&huart1);  // 查询驱动当前能否正常接收。
    fault_latched = UART_Is_Rx_Fault_Latched(&huart1);  // 查询是否已达到不可在运行中恢复的接收故障状态。
    return healthy && !fault_latched;  // 仅当接收健康且未锁存故障时返回 true。
}

// 在控制任务中解码消息，再核对串口接收状态、恢复代次和溢出计数。
// 串口在解码期间发生故障或恢复时，丢弃旧数据、清空解析器，并通知状态机使视觉失效。
// 接收已经通过外层校验的完整帧和本轮时间。
static bool Vision_Commit_Frame(const Struct_Rescue_Frame &frame, uint32_t now_ms,
                                // 带入开始解析时记录的接收代次与溢出计数。
                                uint32_t expected_epoch, uint32_t expected_overflow)
{
    Struct_Vision_Heartbeat hb{};  // 预留心跳消息的解码结果。
    Struct_Match_Config_Cmd cfg{};  // 预留比赛设置消息的解码结果。
    Struct_Vision_State vis{};  // 预留视觉状态消息的解码结果。
    Struct_Bench_Actuator_Cmd cmd{};  // 预留台架舵机消息的解码结果。
    bool decoded = false;  // 解码出一条受支持的消息前保持 false。
    if (frame.msg_type == RESCUE_MSG_HEARTBEAT)  // 根据消息号识别 MaixCAM 心跳。
    {
        decoded = Rescue_Decode_Heartbeat(frame, hb);  // 解出相机运行时间和状态。
    }
    else if (frame.msg_type == RESCUE_MSG_SET_CONFIG)  // 根据消息号识别赛前配置。
    {
        decoded = Rescue_Decode_Set_Config(frame, cfg);  // 解出队色、出发区、模式和物资上限。
    }
    else if (frame.msg_type == RESCUE_MSG_VISION_STATE)  // 根据消息号识别本帧视觉结果。
    {
        decoded = Rescue_Decode_Vision_State(frame, vis);  // 解出视角、目标、物块数和安全标志。
    }
    else if (frame.msg_type == RESCUE_MSG_BENCH_ACTUATOR)  // 根据消息号识别台架舵机命令。
    {
        decoded = Rescue_Decode_Bench_Actuator(frame, cmd);  // 解出开合杆和相机俯仰请求。
    }
    if (!decoded)  // 未识别消息或负载解码失败时跳过本帧。
    {
        // 未识别的类型或负载长度错误时跳过这一帧，继续解析同一批数据。
        return true;  // 通知外层解析器可以继续处理下一帧。
    }

    // 解码放在临界区外，进临界区后再校验串口状态，确保帧交给状态机前接收链路没有换代。
    // 返回 true 表示可以继续解析。状态机仍可能依据比赛阶段或序号拒绝该消息。
    bool commit_ok = false;  // 默认帧尚未通过最终接收状态检查。
    const uint32_t mask = __get_PRIMASK();  // 保存当前 PRIMASK，结束后按原状态恢复中断。
    __disable_irq();  // 暂时屏蔽可屏蔽中断，使校验和提交连续完成。
    bool rx_h = false;  // 接收驱动当前健康状态的输出变量。
    bool rx_f = false;  // 接收锁存故障状态的输出变量。
    uint32_t rx_ep = 0U;  // 接收本次重读的 UART 代次。
    uint32_t rx_ov = 0U;  // 接收本次重读的溢出计数。
    if (Vision_Sample_Rx_State(rx_h, rx_f, rx_ep, rx_ov) &&  // 串口当前必须处于可接收状态。
        rx_ep == expected_epoch && rx_ov == expected_overflow)  // 代次和丢字节计数还必须与开始解析时一致。
    {
        commit_ok = true;  // 标记接收完整性通过，允许向状态机分发。
        if (frame.msg_type == RESCUE_MSG_HEARTBEAT)  // 对心跳帧使用对应的状态机入口。
        {
            // 心跳更新链路存活信息，运行时长也可用于识别相机重启。
            Rescue_Mission.On_Heartbeat(hb, now_ms);  // 用本轮时刻刷新心跳并核对相机运行状态。
        }
        else if (frame.msg_type == RESCUE_MSG_SET_CONFIG)  // 对设置帧使用赛前配置入口。
        {
            // 由状态机决定是否应用队色、出发区、模式和每趟装载上限。
            Rescue_Mission.On_Set_Config(cfg);  // 由状态机检查当前阶段能否应用新设置。
        }
        else if (frame.msg_type == RESCUE_MSG_VISION_STATE)  // 对视觉帧使用观测入口。
        {
            // MaixCAM 已将画面转换为目标方位、围框计数和安全标志。
            // 状态机缓存本帧，再由本轮 Drive_Control 推进任务。
            Rescue_Mission.On_Vision_State(vis, now_ms);  // 提交目标与场地状态，由状态机核对序号和时效。
        }
        else if (frame.msg_type == RESCUE_MSG_BENCH_ACTUATOR)  // 对台架舵机帧使用手动动作入口。
        {
            // 台架舵机命令也经状态机校验，合法目标在本轮随正常舵机更新下发。
            Rescue_Mission.On_Bench_Actuator(cmd);  // 由状态机在允许的台架阶段应用动作。
        }
    }
    else  // 接收状态在解码期间发生变化，进入故障分支。
    {
        Last_Uart_Rx_Epoch = UART_Get_Rx_Epoch(&huart1);  // 保存重启后的当前 UART 代次。
        Last_Vision_Rx_Overflow_Count = Vision_Rx_Overflow_Count;  // 将已出现的溢出计数同步为当前基准。
        Vision_Rx_Tail = Vision_Rx_Head;  // 将读指针追到写指针，丢掉当前积压字节。
        Rescue_Mission.On_Uart_Rx_Fault();  // 使状态机中的旧视觉失效。
        Uart_Rx_Fault_Event_Seq = Uart_Rx_Fault_Event_Seq + 1U;  // 为本次串口故障登记新的遥测事件。
        Vision_Rx_Was_Healthy = false;  // 保留异常标记，便于下轮识别恢复。
    }
    __set_PRIMASK(mask);  // 恢复进入帧提交区前的中断状态。
    if (!commit_ok)  // 状态检查失败时还要清理软件解析状态。
    {
        Vision_Parser.Reset();  // 清掉解析器的半帧和积压帧。
        return false;  // 通知流程终止本次接收处理。
    }
    return true;  // 当前帧的分发结束，流水线可继续解析。
}

// 读取本轮开始解析时已经收到的字节。新到的字节留给下一个控制周期。
// 只有串口接收状态仍有效，并且中途没有恢复或溢出，才发布新的读取下标。
// 按开始时的接收代次处理当前这批字节。
static bool Vision_Drain_Rx(uint32_t now_ms, uint32_t expected_epoch, uint32_t expected_overflow)
{
    uint16_t tail = Vision_Rx_Tail;  // 从全局读指针取得局部遍历起点。
    const uint16_t head = Vision_Rx_Head;  // 固定本轮处理的末尾，新到的数据留到后续周期。
    __DMB();  // 取到写指针后再读取缓冲中的数据。
    Struct_Rescue_Frame frame;  // 保存每次从解析器取出的完整帧。
    // 解析器内部可能已缓存完整帧，先交给状态机。随后逐字节喂入新的串口数据，
    // 并把随本次输入解析出来的完整帧按顺序交付。
    while (Vision_Parser.Poll_Buffered_Frame(frame))  // 先消费解析器中已经形成的帧。
    {
        // 每一帧提交时再次检查串口是否仍属于同一代次。
        if (!Vision_Commit_Frame(frame, now_ms, expected_epoch, expected_overflow))
        {
            return false;  // 若缓存帧提交遇到接收故障，立即结束本批处理。
        }
    }
    while (tail != head)  // 从当前读指针遍历到本轮快照末尾。
    {
        const uint8_t byte = Vision_Rx_Ring[tail];  // 读取下一待处理字节。
        tail = static_cast<uint16_t>((tail + 1U) % Vision_Rx_Ring_Size);  // 在环形数组内推进局部读指针。
        if (!Vision_Parser.Feed_Byte(byte, frame))  // 将字节送入协议解析器，等待形成完整帧。
        {
            continue;  // 尚未形成完整帧时继续喂下一字节。
        }
        do  // 至少处理当前完整帧一次。
        {
            // 用同一批接收状态校验并提交这帧。
            if (!Vision_Commit_Frame(frame, now_ms, expected_epoch, expected_overflow))
            {
                return false;  // 帧提交遇到接收故障时结束本批读取。
            }
        } while (Vision_Parser.Poll_Buffered_Frame(frame));  // 按接收顺序取出随后能够解析的完整帧。
    }
    bool tail_ok = false;  // 默认还没有安全发布新的读指针。
    // 接收异常时丢弃整批旧数据。确认无异常后才移动 Tail，释放这批字节占用的空间。
    const uint32_t mask = __get_PRIMASK();  // 保存读指针提交前的中断屏蔽状态。
    __disable_irq();  // 关中断，防止本次检查与指针写入之间出现接收故障。
    bool rx_h = false;  // 预留重新读取的接收健康标志。
    bool rx_f = false;  // 预留重新读取的锁存故障标志。
    uint32_t rx_ep = 0U;  // 预留重新读取的接收代次。
    uint32_t rx_ov = 0U;  // 预留重新读取的环缓冲溢出计数。
    if (Vision_Sample_Rx_State(rx_h, rx_f, rx_ep, rx_ov) &&  // 串口仍然健康且未锁存故障才可考虑提交。
        rx_ep == expected_epoch && rx_ov == expected_overflow)  // 代次和溢出计数均需与解析前吻合。
    {
        Vision_Rx_Tail = tail;  // 释放本次消费过的环形缓冲空间。
        tail_ok = true;  // 标记新的读边界已提交。
    }
    else  // 接收不连贯时丢弃原读取结果。
    {
        Last_Uart_Rx_Epoch = UART_Get_Rx_Epoch(&huart1);  // 记下当前实际接收代次，作为下一轮比较基准。
        Last_Vision_Rx_Overflow_Count = Vision_Rx_Overflow_Count;  // 记下当前实际丢字节计数。
        Vision_Rx_Tail = Vision_Rx_Head;  // 跳过当前缓存的所有尚未解析数据。
        Rescue_Mission.On_Uart_Rx_Fault();  // 通知状态机旧观测不可用于运动。
        Uart_Rx_Fault_Event_Seq = Uart_Rx_Fault_Event_Seq + 1U;  // 记录本次接收异常，等待遥测报告。
        Vision_Rx_Was_Healthy = false;  // 标记需要等串口重新健康。
    }
    __set_PRIMASK(mask);  // 恢复读指针提交前的中断状态。
    if (!tail_ok)  // 提交读指针失败时执行本地清理。
    {
        Vision_Parser.Reset();  // 清理解析器残留字节，供下次重新找帧头。
        return false;  // 向控制循环报告本批数据处理失败。
    }
    return true;  // 当前批次已完整消费。
}

// 依据电源、故障、脱困、队色和电量选择灯色。由状态任务统一实际刷新灯带。
// 根据电池、硬件和比赛阶段计算 RGB，实际刷灯由状态任务执行。
static Struct_WS2812_Color Compute_Status_LED(bool battery_ready, bool hardware_ready, uint32_t now_ms)
{
    // 电池低压/采样故障优先级最高，恒亮纯红。
    // 供电未通过或状态机锁停时，红灯具有最高优先级。
    if (!battery_ready || Rescue_Mission.Get_State() == MISSION_FAULT_STOP)
    {
        return {255U, 0U, 0U};  // 返回全亮红色提示未就绪或故障。
    }
    if (Rescue_Mission.Get_State() == MISSION_ESCAPE_RECOVERY)  // 识别比赛状态机正在进行脱困。
    {
        return {220U, 180U, 0U};  // 返回偏黄的颜色提示脱困。
    }

    const uint8_t team = Rescue_Mission.Get_Team();  // 读取状态机已经采用的队色。
    // 已选队但尚未满足硬件就绪时，每 250 ms 在亮、暗两级队色之间切换。
    const bool pulse_dim = !hardware_ready && (((now_ms / 250U) & 1U) != 0U);  // 硬件未就绪时，让队色每 250 ms 交替亮暗。
    if (team == RESCUE_TEAM_RED)  // 已选红方时按红方色值显示。
    {
        // 根据闪烁阶段选择暗红或亮红。
        return pulse_dim ? Struct_WS2812_Color{60U, 0U, 10U} : Struct_WS2812_Color{255U, 0U, 30U};
    }
    if (team == RESCUE_TEAM_BLUE)  // 已选蓝方时按蓝方色值显示。
    {
        // 根据闪烁阶段选择暗蓝或亮蓝。
        return pulse_dim ? Struct_WS2812_Color{0U, 10U, 60U} : Struct_WS2812_Color{0U, 40U, 255U};
    }

    const uint8_t green = Battery_LED_Green;  // 未选队时取电池对应的绿色分量。
    return {static_cast<uint8_t>(255U - green), green, 0U};  // 随电量降低将颜色从绿逐步调向红。
}

// 把累计航向折回一圈，并转换为遥测用的百分之一度。无效航向返回 0。
static int16_t Wrap_Heading_Cdeg(float heading_rad)  // 将底盘累计航向转换为串口使用的百分之一度。
{
    if (!std::isfinite(heading_rad))  // 先检查航向是否为有限数，避免异常值进入整数换算。
    {
        return 0;  // 无效值用零填入这一遥测字段。
    }
    float deg = heading_rad * (180.0f / 3.14159265358979323846f);  // 用 180/π 把弧度换成度。
    deg = std::fmod(deg + 180.0f, 360.0f);  // 将偏移后的角度按 360° 取余。
    if (deg < 0.0f)  // 负角度的浮点余数可能仍为负。
    {
        deg += 360.0f;  // 将负余数移入 0 到 360° 的一圈。
    }
    deg -= 180.0f;  // 还原偏移，使输出落在 −180° 到 180° 一带。
    // 乘 100 后舍入并限幅为协议中的有符号整数。
    return static_cast<int16_t>(std::clamp(std::lround(deg * 100.0f), -18000L, 18000L));
}

static uint16_t Remote_Pitch_Pulse_Us(uint16_t value)
{
    // CH3 从 200 到 1800 时，目标从近视端线性变化到平视端。
    constexpr uint32_t stick_min = 200U;
    constexpr uint32_t stick_max = 1800U;
    constexpr uint32_t span = stick_max - stick_min;
    const uint32_t offset = std::clamp<uint32_t>(value, stick_min, stick_max) - stick_min;
    return static_cast<uint16_t>((Pitch_Near_Us * (span - offset) + Pitch_Far_Us * offset + span / 2U) / span);
}

static uint16_t Remote_Gate_Pulse_Us(uint16_t value)
{
    // CH6 右拨杆约 200 时闭杆，1000 时半开，1800 时开杆。
    if (value < 600U) { return Gate_Closed_Us; }
    if (value < 1400U) { return (Gate_Open_Us + Gate_Closed_Us) / 2U; }
    return Gate_Open_Us;
}

/**
 * @brief 执行一次整车控制，由 controlTask 每 1 ms 调用。
 * @details 汇总电池、IMU、轮速、按键、视觉和遥控输入。
 * 选定舵机目标和底盘动作后，由直行或差速控制器计算轮扭矩，电机驱动将其转换为 CAN 电流指令。
 * 周期末发布灯色和遥测，供 statusTask 上报。
 */
static void Drive_Control()  // 执行控制任务的一个周期，汇总反馈并提交本轮动作。
{
    std::array<float, 2> angle;  // 保存两轮已经统一方向的累计转角，单位弧度。
    std::array<float, 2> speed;  // 保存两轮已经统一方向的角速度，单位 rad/s。
    std::array<uint32_t, 2> fb_seq = {};  // 保存两轮当前反馈序号，用于判断是否为新样本。
    std::array<uint32_t, 2> fb_ms = {};  // 保存两轮当前反馈到达的毫秒时间。
    bool feedback_fresh = true;  // 先假定双轮反馈都新鲜，再逐侧检查。
    bool latch_standstill_now = false;  // 记录本轮是否已经取得停车后的反馈边界。
    std::array<uint32_t, 2> latch_seq = {};  // 保存确定停车边界时两侧的反馈序号。
    std::array<uint32_t, 2> latch_ms = {};  // 保存确定停车边界时两侧的反馈时间。
    // CAN 中断可以抢占该任务，确保同一轮转角、速度、时间戳与待确认零扭矩发完边界来自同一快照。
    const uint32_t primask = __get_PRIMASK();  // 保存进入反馈读取区前的中断屏蔽状态。
    __disable_irq();  // 暂停 CAN、ADC 等回调，读取一致的反馈快照。
    const uint32_t now_ms = HAL_GetTick();  // 用同一个 HAL 毫秒时刻核对本轮反馈时效。
    for (uint8_t i = 0; i < 2; ++i)  // 依次读取右轮和左轮。
    {
        angle[i] = M2006_Direction[i] * M2006[i].Get_Now_Angle();  // 把原始编码器角度转换成车体前进为正。
        speed[i] = M2006_Direction[i] * M2006[i].Get_Now_Omega();  // 把原始轮速转换成车体前进为正。
        fb_seq[i] = M2006_Feedback_Seq[i];  // 复制本侧反馈序号到本轮快照。
        fb_ms[i] = M2006_Last_Feedback_Ms[i];  // 复制本侧最后一次有效反馈时间。
        feedback_fresh &= M2006_Feedback_Received[i] &&  // 本侧必须已经收到过有效反馈。
                          (uint32_t)(now_ms - fb_ms[i]) < M2006_Feedback_Timeout_Ms;  // 反馈还必须小于允许的超时时长。
        if (Standstill_Zero_Tx_Armed[i] && !Standstill_Zero_Tx_Occurred[i])  // 仅检查已登记但尚未确认发出的零扭矩帧。
        {
            FDCAN_HandleTypeDef &can = (i == 0U) ? hfdcan1 : hfdcan2;  // 通过轮索引选择对应的 CAN 外设。
            // 查询当前跟踪的具体零扭矩帧是否发送成功。
            if (CAN_Is_Tx_Buffer_Occurred(&can, Standstill_Zero_Tx_Buffer[i]))
            {
                Standstill_Zero_Tx_Occurred[i] = true;  // 记录该侧零扭矩帧已上总线。
            }
            // 发送请求消失却没有成功标志时，不得用作停稳边界。
            else if (!HAL_FDCAN_IsTxBufferMessagePending(&can, Standstill_Zero_Tx_Buffer[i]))
            {
                // 请求已经退出待发队列，但没有成功发送标记，可能被撤销或被总线复位清掉。
                // 这一条不能计作停稳确认所需的零扭矩帧。
                Standstill_Zero_Tx_Armed[i] = false;  // 取消本侧跟踪，后续可登记下一条零扭矩帧。
            }
        }
    }
    // 任一路总线已锁存离线时，之前的发送记录不能继续作为依据。
    if (CAN_Is_Bus_Off_Latched(&hfdcan1) || CAN_Is_Bus_Off_Latched(&hfdcan2))
    {
        // 总线离线会经 HAL_FDCAN_Stop 清空发送请求，立刻失效待确认停稳证明。
        Standstill_Zero_Tx_Armed[0] = Standstill_Zero_Tx_Armed[1] = false;  // 撤销两侧正在跟踪的零扭矩请求。
        // 清除两侧已发送标志，等待新的停车命令。
        Standstill_Zero_Tx_Occurred[0] = Standstill_Zero_Tx_Occurred[1] = false;
    }
    else if (Standstill_Zero_Tx_Armed[0] && Standstill_Zero_Tx_Occurred[0] &&  // 确认 CAN1 正在跟踪的零扭矩帧已发出。
             Standstill_Zero_Tx_Armed[1] && Standstill_Zero_Tx_Occurred[1] &&  // 同时确认 CAN2 对应零扭矩帧也已发出。
             // 两条总线的 FIFO 都已排空，旧轮速不能越过此次边界。
             CAN_Is_Rx_Fifo0_Empty(&hfdcan1) && CAN_Is_Rx_Fifo0_Empty(&hfdcan2))
    {
        latch_standstill_now = true;  // 标记本轮可以记录停车确认起点。
        latch_seq = fb_seq;  // 保存此刻的双侧反馈序号。
        latch_ms = fb_ms;  // 保存此刻的双侧反馈时间。
        Standstill_Zero_Tx_Armed[0] = Standstill_Zero_Tx_Armed[1] = false;  // 本次零扭矩跟踪已经完成，清除登记状态。
        // 清掉已发标志，后续停稳依据使用新反馈。
        Standstill_Zero_Tx_Occurred[0] = Standstill_Zero_Tx_Occurred[1] = false;
    }
    // IMU 任务发布的是同一次采样的航向和角速度。超过 30 ms 后这组数据退出发车条件。
    // IMU 有效标志为真且采样年龄小于 30 ms 才可使用。
    const bool attitude_fresh = Attitude_Valid && (uint32_t)(now_ms - Attitude_Sample_Ms) < 30U;
    const bool imu_quiet = Imu_Quiet;  // 读取 IMU 任务发布的静止判断。
    const float heading = Heading_Rad;  // 读取本次快照的累计航向，单位弧度。
    const float yaw_rate = Yaw_Rate_Rad_S;  // 读取本次快照的航向角速度，单位 rad/s。
    bool battery_ready = Battery.Can_Run();  // 取得当前电池是否允许供电和运动。
    bool battery_fault = Battery.Is_Fault_Latched();  // 区分真实锁存故障与上电时暂无有效采样。
    float pack_voltage = Battery.Get_Pack_Voltage();  // 保存当前电池包电压，供遥测输出。
    __set_PRIMASK(primask);  // 恢复进入反馈快照前的中断状态。

    // 两路零扭矩帧确实发出且接收 FIFO 已清空后，记录停车确认的反馈起点。
    // 状态机还要等两侧电机分别回报更新的静止样本，确认后才能继续。
    if (latch_standstill_now)  // 快照中已取得停车后的新边界时交给状态机。
    {
        // 以这次序号和时间为起点等待双轮后续反馈。
        Rescue_Mission.Latch_Standstill_Boundary(latch_seq.data(), latch_ms.data());
    }
    else if (!Rescue_Mission.Is_Standstill_Gate_Pending_Boundary())  // 状态机已经不再等待零扭矩发送边界时清理记录。
    {
        Standstill_Zero_Tx_Armed[0] = Standstill_Zero_Tx_Armed[1] = false;  // 取消两侧过期的缓冲位跟踪。
        Standstill_Zero_Tx_Occurred[0] = Standstill_Zero_Tx_Occurred[1] = false;  // 清除两侧过期的发送成功记号。
    }

    // 1 ms 控制任务仅做非阻塞 RX 健康与纪元检查，绝不阻塞调用 HAL DMA 中止/重初始化；
    // 瞬态 RX 恢复或环缓冲溢出仅失效视觉并抑制运动，留待新帧安全重评估，同时保留诊断位直至 50 ms 遥测发出；
    // 仅永久 DMA 故障锁存（uart_rx_perm_fault）才触发硬故障锁停。
    bool uart_rx_healthy = false;  // 保存控制循环看到的 UART 接收健康状态。
    bool uart_rx_perm_fault = false;  // 保存影响比赛起步的 UART 锁存故障。
    uint32_t uart_rx_epoch = 0U;  // 保存开始处理本批字节时的 DMA 接收代次。
    uint32_t uart_rx_overflow = 0U;  // 保存本批处理前的累计丢字节数。
    bool need_drain = false;  // 记录本轮是否可以进入字节解析。
    bool need_parser_reset = false;  // 记录本轮结束临界区后是否清空解析器。
    {
        const uint32_t rx_mask = __get_PRIMASK();  // 保存检查接收状态前的 PRIMASK。
        __disable_irq();  // 暂停接收回调以成组读写接收状态。
        // 读取 UART 驱动健康状态、代次及环缓冲溢出情况。
        Vision_Sample_Rx_State(uart_rx_healthy, uart_rx_perm_fault, uart_rx_epoch, uart_rx_overflow);
        // 溢出计数变化说明至少有一个字节丢失。
        const bool overflow_occurred = (uart_rx_overflow != Last_Vision_Rx_Overflow_Count);
        // 接收故障、代次变化或丢字节时作废旧数据。
        if (!uart_rx_healthy || uart_rx_perm_fault || uart_rx_epoch != Last_Uart_Rx_Epoch || overflow_occurred)
        {
            // 接收重启意味着旧帧可能被截断，溢出意味着帧中可能缺字节。
            // 将 Tail 追到 Head，废弃旧视觉。本轮以视觉不可用交给状态机。
            Last_Uart_Rx_Epoch = UART_Get_Rx_Epoch(&huart1);  // 同步最近观察到的实际 UART 代次。
            Last_Vision_Rx_Overflow_Count = Vision_Rx_Overflow_Count;  // 同步最近观察到的实际丢字节数。
            Vision_Rx_Tail = Vision_Rx_Head;  // 把控制任务读指针移到写指针，丢掉旧缓存。
            Rescue_Mission.On_Uart_Rx_Fault();  // 清除状态机缓存视觉结果的有效性。
            Uart_Rx_Fault_Event_Seq = Uart_Rx_Fault_Event_Seq + 1U;  // 累计一次待遥测报告的接收故障。
            // 记录驱动是否已健康，用于下次识别恢复边界。
            Vision_Rx_Was_Healthy = uart_rx_healthy && !uart_rx_perm_fault && !overflow_occurred;
            uart_rx_healthy = false;  // 本轮对状态机按接收异常处理。
            need_parser_reset = true;  // 退出关中断区后清空解析器。
        }
        else  // 接收状态和代次一致时，可准备读取字节。
        {
            if (!Vision_Rx_Was_Healthy)  // 如果上次接收曾异常，再清一次恢复前的积压。
            {
                // 第一次恢复健康时再划一道边界。从之后收到的完整帧重新建立视觉。
                Vision_Rx_Tail = Vision_Rx_Head;  // 以当前写指针为恢复后的新起点。
                Vision_Rx_Was_Healthy = true;  // 更新为已恢复健康。
                need_parser_reset = true;  // 把解析器内部以前的半帧一并清掉。
            }
            need_drain = true;  // 放行本轮的接收解析。
        }
        __set_PRIMASK(rx_mask);  // 恢复进入串口状态检查前的中断状态。
    }
    if (need_parser_reset)  // 软件解析器需要重同步时，在关中断区外复位。
    {
        Vision_Parser.Reset();  // 等后续字节重新组成完整帧。
    }
    // 按刚采集的代次和溢出计数尝试处理本批字节。
    if (need_drain && !Vision_Drain_Rx(now_ms, uart_rx_epoch, uart_rx_overflow))
    {
        uart_rx_healthy = false;  // 解析期间出现故障时，本轮视觉仍按不可用处理。
        uart_rx_perm_fault = UART_Is_Rx_Fault_Latched(&huart1);  // 重新检查驱动是否已经锁存永久接收故障。
    }

    // 舵机控制：等待首帧有效电池采样后再启动 PWM；真实电池故障或 PWM 启动失败则永久锁停。
    if (battery_fault || Servos_Fault_Latched)  // 电池已有真实故障或舵机已锁存失败时进入停波分支。
    {
        Servos_Fault_Latched = true;  // 保持舵机故障锁存，避免后续自行启动。
        Gate_Servo.Disable();  // 停止倒 L 杆 PWM 输出。
        Pitch_Servo.Disable();  // 停止相机俯仰 PWM 输出。
    }
    else if (battery_ready)  // 电池准备好后才允许启动舵机。
    {
        if (!Servos_Started)  // 两路已经启动时无需重复打开。
        {
            const bool gate_ok = Gate_Servo.Enable();  // 请求启动倒 L 杆通道并记录返回值。
            const bool pitch_ok = Pitch_Servo.Enable();  // 请求启动俯仰通道并记录返回值。
            if (gate_ok && pitch_ok)  // 两个通道同时成功后才认定已启动。
            {
                Servos_Started = true;  // 登记两路 PWM 都已启动。
            }
            else  // 任一路启动失败时整组停止。
            {
                Servos_Fault_Latched = true;  // 锁存本次舵机启动失败。
                Gate_Servo.Disable();  // 即使倒 L 杆已经开启，也关闭它的 PWM。
                Pitch_Servo.Disable();  // 关闭另一侧，避免两路状态不一致。
            }
        }
    }
    else  // 没有锁存故障但电池还未准备好时暂时停波。
    {
        // 冷启动尚未收到首帧有效 ADC 采样：保持 PWM 关闭，但不锁死故障。
        Gate_Servo.Disable();  // 等到有效电池采样前关闭开合杆 PWM。
        Pitch_Servo.Disable();  // 等到有效电池采样前关闭相机俯仰 PWM。
    }

    // 两轮各自低于 0.1 rad/s 且反馈未超时才算静止。发车还会看陀螺仪静止标志，
    // 避免车轮读数很小但车身仍在转动时接受启动。
    // 双轮反馈有效且各自低于 0.1 rad/s 才视为静止。
    const bool wheels_still = feedback_fresh && std::fabs(speed[0]) < 0.1f && std::fabs(speed[1]) < 0.1f;
    const bool can1_ready = Drive_Tx_Ready(hfdcan1);  // 检查右轮 CAN 通道能否接收下一条指令。
    const bool can2_ready = Drive_Tx_Ready(hfdcan2);  // 检查左轮 CAN 通道能否接收下一条指令。
    const bool button_pressed = Drive_Button_Pressed(now_ms);  // 取本轮已消抖的 USER KEY 按下事件。

    // 用相邻两次有效的轮角度和航向计算本周期的位移与转角。反馈失效后重新建立参考，
    // 避免把失联期间的累计变化算进一个控制周期。
    float forward_delta_m = 0.0f;  // 前进位移增量初值为 0 m。
    float yaw_delta_rad = 0.0f;  // 航向增量初值为 0 rad。
    if (feedback_fresh && attitude_fresh)  // 本轮编码器和 IMU 同时有效才可更新里程。
    {
        if (Drive_Prev_Odom_Valid)  // 上轮数据也有效时才可计算跨轮差值。
        {
            forward_delta_m = 0.5f * Drive_Wheel_Radius_M *  // 以两轮平均滚动距离估算前进位移。
                              // 用左右轮当前转角分别减去各自上轮转角。
                              ((angle[0] - Drive_Prev_Angle[0]) + (angle[1] - Drive_Prev_Angle[1]));
            yaw_delta_rad = heading - Drive_Prev_Heading_Rad;  // 用累积航向之差得到本轮转角。
        }
        Drive_Prev_Angle = angle;  // 保存当前两侧转角供下一轮使用。
        Drive_Prev_Heading_Rad = heading;  // 保存当前航向供下一轮使用。
        Drive_Prev_Odom_Valid = true;  // 标记本轮数据可作为下次计算参考。
    }
    else  // 任一传感器失效时作废差值基准。
    {
        Drive_Prev_Odom_Valid = false;  // 恢复时要重新积累两轮有效数据后才计算增量。
    }

    // 前面的状态采集和串口解析期间，中断仍可能报告故障。下方先重新检查硬件，
    // 再在同一段关中断区间里更新状态机、投递电机帧并发布遥测。
    // 这样 UART 错误回调无法插在最终校验和动作提交之间。CAN 外设此时仍在运行，
    // 所以两路发送前后还要读硬件状态，处理提交窗口中发生的 Bus-Off。
    bool is_bench_mode = false;  // 保存状态机当前是否处于台架模式。
    bool ready = false;  // 保存最终校验后的硬件就绪结果。
    bool can_launch_commit = false;  // 保存本轮可否接受发车请求。
    bool reset_parser_after_commit = false;  // 记录最终提交后是否要复位解析器。
    Struct_Mission_Output cmd{};  // 预留本轮要执行的状态机输出。
    std::array<float, 2> torque = {};  // 准备本轮的右、左轮扭矩，默认都为零。
    {
        const uint32_t commit_mask = __get_PRIMASK();  // 保存最终提交区开始前的 PRIMASK。
        __disable_irq();  // 屏蔽中断，使最终验证和动作提交连续完成。
        // 在最终原子提交临界区内使用当前最新滴答重新校验电池、CAN 硬件/中断 Bus-Off 与 UART RX 状态，
        // 防止采样后推进的 SysTick 或 ADC/CAN/UART 中断造成误超时或与发车/扭矩/供电/遥测提交发生竞态。
        const uint32_t commit_now_ms = HAL_GetTick();  // 读取当前 HAL tick，用于这一次最终电池超时检查。
        Battery.Check_Timeout(commit_now_ms);  // 若离最后一帧有效采样太久，更新电池故障状态。
        battery_ready = Battery.Can_Run();  // 重新读取电池是否允许供电，避免沿用早先的结果。
        battery_fault = Battery.Is_Fault_Latched();  // 重新读取电池锁存故障标志。
        pack_voltage = Battery.Get_Pack_Voltage();  // 重新取得当前电池电压，供本轮遥测。
        Battery_LED_Green = Battery.Get_LED_Green();  // 更新电量灯色的绿色分量。
        BSP_Power.Set_DC24_0(battery_ready);  // 按电池状态更新第一路 24 V 供电。
        BSP_Power.Set_DC24_1(battery_ready);  // 按电池状态更新第二路 24 V 供电。
        BSP_Power.Set_DC5(battery_ready && Board_Enable_DC5_Rail);  // 电池允许且板载 5 V 策略开启时才打开 5 V。
        if (battery_fault || Servos_Fault_Latched)  // 根据提交时最新的电池或舵机故障决定停波。
        {
            Servos_Fault_Latched = true;  // 记住故障，后续周期维持锁存。
            Gate_Servo.Disable();  // 停止倒 L 杆舵机 PWM。
            Pitch_Servo.Disable();  // 停止相机俯仰舵机 PWM。
        }
        else if (!battery_ready)  // 启动阶段电池仍未就绪时，也暂时停波。
        {
            Gate_Servo.Disable();  // 保持倒 L 杆通道关闭。
            Pitch_Servo.Disable();  // 保持相机俯仰通道关闭。
        }
        const bool servos_ready_commit =  // 计算本轮提交时的双舵机就绪条件。
            // 要求两路曾成功启动、当前都已开启，且没有锁存故障。
            Servos_Started && !Servos_Fault_Latched && Gate_Servo.Is_Enabled() && Pitch_Servo.Is_Enabled();

        bool can1_bus_off = CAN_Consume_Bus_Off(&hfdcan1);  // 读取并处理 CAN1 的离线事件。
        bool can2_bus_off = CAN_Consume_Bus_Off(&hfdcan2);  // 读取并处理 CAN2 的离线事件。
        bool can_bus_off = can1_bus_off || can2_bus_off;  // 任一路离线就视为底盘 CAN 不完整。
        if (can_bus_off)  // 检测到离线时立即清理之前的停车发送记录。
        {
            Standstill_Zero_Tx_Armed[0] = Standstill_Zero_Tx_Armed[1] = false;  // 取消跟踪两侧旧的零扭矩帧。
            Standstill_Zero_Tx_Occurred[0] = Standstill_Zero_Tx_Occurred[1] = false;  // 废弃这两条旧请求的发送完成状态。
            Can_Tx_Fault_Event_Seq = Can_Tx_Fault_Event_Seq + 1U;  // 产生一个新的 CAN 诊断事件，供遥测报告。
        }

        bool rx_ok_now = false;  // 预留提交时重新获得的串口健康标志。
        bool rx_perm_fault_now = false;  // 预留提交时重新获得的永久故障标志。
        uint32_t rx_epoch_now = 0U;  // 预留提交时重新获得的接收代次。
        uint32_t rx_overflow_now = 0U;  // 预留提交时重新获得的累计丢字节数。
        // 在临界区内同时读取这四项。
        Vision_Sample_Rx_State(rx_ok_now, rx_perm_fault_now, rx_epoch_now, rx_overflow_now);
        // 判断初次解析之后是否又出现环缓冲溢出。
        const bool rx_overflow_changed = (rx_overflow_now != Last_Vision_Rx_Overflow_Count);
        // 新的故障、溢出或接收代次变化都会影响当前动作。
        if (!rx_ok_now || rx_perm_fault_now || rx_epoch_now != Last_Uart_Rx_Epoch || rx_overflow_changed)
        {
            Last_Uart_Rx_Epoch = UART_Get_Rx_Epoch(&huart1);  // 更新至提交时实际观察到的 UART 代次。
            Last_Vision_Rx_Overflow_Count = Vision_Rx_Overflow_Count;  // 更新至提交时实际观察到的溢出计数。
            Vision_Rx_Tail = Vision_Rx_Head;  // 丢弃这批尚未消费的环形缓冲数据。
            Rescue_Mission.On_Uart_Rx_Fault();  // 使故障之前的视觉缓存失效。
            Uart_Rx_Fault_Event_Seq = Uart_Rx_Fault_Event_Seq + 1U;  // 为这次新异常登记故障事件。
            uart_rx_healthy = false;  // 本轮提交按串口不健康处理。
            uart_rx_perm_fault = uart_rx_perm_fault || rx_perm_fault_now;  // 保留此前已观察到或刚出现的永久故障。
            // 记录当前健康情况，用于后续识别恢复。
            Vision_Rx_Was_Healthy = rx_ok_now && !rx_perm_fault_now && !rx_overflow_changed;
            reset_parser_after_commit = true;  // 标记退出最终提交区后重置解析器。
        }

        // 发车要求硬件就绪、车轮与 IMU 静止。比赛模式额外检查舵机和串口，
        // 选队、舵机到位与远视帧由状态机复核。
        // 读取状态机当前选择的比赛或台架模式。
        is_bench_mode = (Rescue_Mission.Get_Run_Mode() == RESCUE_MODE_BENCH_STRAIGHT);
        ready = battery_ready && feedback_fresh && attitude_fresh &&  // 基本条件为电池、电机反馈和 IMU 都已就绪。
                can1_ready && can2_ready && !can_bus_off &&  // 两路 CAN 都须能发送，而且不能离线。
                // 台架直接使用上述条件，比赛模式还要求双舵机准备好且串口未锁存故障。
                (is_bench_mode || (servos_ready_commit && !uart_rx_perm_fault));
        const bool can_start = ready && wheels_still && imu_quiet;  // 发车前还要求两侧轮和 IMU 都处于静止状态。
        can_launch_commit = can_start && (is_bench_mode || uart_rx_healthy);  // 比赛发车须再通过实时串口健康检查。

        // 从上一轮的目标取脉宽，用于检查本轮反馈。状态机若在这轮切换目标，
        // 新目标的到位情况要等之后的舵机更新再判断。
        // 把状态机上轮的倒 L 杆目标换成脉宽。
        const uint16_t desired_gate_us = Rescue_Mission.Is_Gate_Closed_Cmd() ? Gate_Closed_Us : Gate_Open_Us;
        // 把状态机上轮的相机位置目标换成脉宽。
        const uint16_t desired_pitch_us = Rescue_Mission.Is_Camera_Near_Cmd() ? Pitch_Near_Us : Pitch_Far_Us;

        // 保存进入本轮前的比赛状态，用于判断是否刚发车。
        const Enum_Mission_State prev_state = Rescue_Mission.Get_State();
        Struct_Sbus_Input remote_input{};
        Struct_Mission_Output remote_cmd{};
        bool remote_selected = false;
        if (prev_state == MISSION_PRE_MATCH)
        {
            const bool chassis_still = can_start && !Chassis_Drive.Is_Active() && !Straight_Drive.Is_Running();
            remote_input = SBUS_Get_Input();
            remote_selected = Remote_Drive.Update(remote_input, is_bench_mode,
                                                  ready && !Chassis_Drive.Is_Stalled() && !Chassis_Drive.Is_Motion_Aborted(),
                                                  chassis_still, button_pressed, remote_cmd);
        }
        can_launch_commit = can_launch_commit && !remote_selected;  // 遥控占用底盘时禁止任务发车。
        Struct_Mission_Inputs mission_in{};  // 创建本轮交给状态机的输入结构。
        // 把底层反馈整理成状态机关心的条件。舵机需要已稳定且目标脉宽与当前动作相符，
        // 否则上一个动作的到位标志会误放行新的动作。
        mission_in.now_ms = now_ms;  // 传入本轮的时间快照，供状态机处理超时。
        mission_in.hardware_ready = ready;  // 传入综合后的硬件就绪条件。
        mission_in.can_launch = can_launch_commit;  // 传入允许响应发车按键的条件。
        // 台架无需视觉，比赛按本轮实际 UART 健康状态判断。
        mission_in.uart_rx_healthy = is_bench_mode || uart_rx_healthy;
        mission_in.button_pressed = button_pressed;  // 传入本轮已确认的按键按下事件。
        // 单段直行由旧直行控制器报告状态。正方形与比赛动作共用定距、定角底盘控制器。
        const bool use_straight_drive = prev_state == MISSION_BENCH_STRAIGHT && !Rescue_Mission_Config.bench_square;
        mission_in.chassis_active = use_straight_drive ? Straight_Drive.Is_Running() : Chassis_Drive.Is_Active();
        mission_in.wheels_still = wheels_still;  // 传入双轮测得的静止状态。
        mission_in.chassis_motion_done = Chassis_Drive.Is_Motion_Done();  // 告知状态机上一个定距或定角动作是否完成。
        mission_in.chassis_motion_aborted = Chassis_Drive.Is_Motion_Aborted();  // 告知状态机动作是否中途被撤销。
        mission_in.chassis_stalled = Chassis_Drive.Is_Stalled();  // 告知状态机底盘是否检测到堵转。
        // 开合杆的软件到位需在两路舵机均正常的前提下成立。
        mission_in.gate_settled = servos_ready_commit && Gate_Servo.Is_Settled() &&
                                  // 开合杆当前目标还必须与状态机要求一致。
                                  (Gate_Servo.Get_Target_Us() == desired_gate_us);
        // 相机俯仰同样要在舵机可用时完成软件到位。
        mission_in.camera_settled = servos_ready_commit && Pitch_Servo.Is_Settled() &&
                                    // 相机脉宽目标必须对应状态机当前要求的视角。
                                    (Pitch_Servo.Get_Target_Us() == desired_pitch_us);
        mission_in.forward_delta_m = forward_delta_m;  // 传入本周期的前向位移，单位米。
        mission_in.yaw_delta_rad = yaw_delta_rad;  // 传入本周期的航向变化，单位弧度。
        mission_in.motor_feedback_seq[0] = fb_seq[0];  // 提供右轮反馈序号用于停稳检查。
        mission_in.motor_feedback_seq[1] = fb_seq[1];  // 提供左轮反馈序号用于停稳检查。
        mission_in.motor_feedback_ms[0] = fb_ms[0];  // 提供右轮反馈时间用于停稳检查。
        mission_in.motor_feedback_ms[1] = fb_ms[1];  // 提供左轮反馈时间用于停稳检查。
        mission_in.use_motor_feedback_seq = true;  // 启用停车后的新反馈验证。

        cmd = Rescue_Mission.Update(mission_in);  // 根据硬件反馈、当前阶段和缓存视觉决定本轮动作。
        if (remote_selected)
        {
            cmd.drive_action = remote_cmd.drive_action;
            cmd.linear_mps = remote_cmd.linear_mps;
            cmd.angular_rad_s = remote_cmd.angular_rad_s;
        }
        if (Rescue_Mission.Consume_Pre_Match_Rx_Fence())  // 状态机要求重新划分赛前视觉边界时处理旧数据。
        {
            // 开杆、远视首次到位时丢掉队列中的旧字节，稍后一起清空解析器的半帧。
            // 后续帧还要回传本次到位代号，才能参与比赛发车判断。
            Vision_Rx_Tail = Vision_Rx_Head;  // 令读指针追到写指针，丢弃到位前的缓存字节。
            reset_parser_after_commit = true;  // 退出临界区时一并清掉解析器内部的旧半帧。
        }

        // 手动使能后，CH3 控制相机俯仰，CH6 控制倒 L 杆。退出手动即恢复任务目标。
        if (servos_ready_commit)
        {
            const bool manual_servos = remote_selected && Remote_Drive.Is_Manual();
            const uint16_t gate_us = manual_servos
                ? Remote_Gate_Pulse_Us(remote_input.right_switch)
                : (cmd.gate_closed ? Gate_Closed_Us : Gate_Open_Us);
            const uint16_t pitch_us = manual_servos
                ? Remote_Pitch_Pulse_Us(remote_input.left_stick_y)
                : (cmd.camera_near ? Pitch_Near_Us : Pitch_Far_Us);
            Gate_Servo.Set_Target_Us(gate_us);
            Pitch_Servo.Set_Target_Us(pitch_us);
            Gate_Servo.Update_1ms();  // 更新倒 L 杆 PWM 的本轮缓动步进。
            Pitch_Servo.Update_1ms();  // 更新相机舵机 PWM 的本轮缓动步进。
        }

        // 硬件未就绪时保持零扭矩。台架正方形和比赛模式按 drive_action
        // 切换速度控制、定距、定角或停车，KEEP 则继续当前动作。
        if (!ready)  // 硬件未就绪时，不让任一个底盘继续执行。
        {
            Straight_Drive.Stop();  // 取消台架直行动作。
            Chassis_Drive.Emergency_Stop();  // 立即清空比赛底盘的运动目标。
        }
        else if (cmd.drive_action == DRIVE_ACTION_BENCH_STRAIGHT)  // 台架直行命令使用独立的 1 米控制器。
        {
            Chassis_Drive.Emergency_Stop();  // 清空比赛底盘命令，避免两个控制器同时给指令。
            // 进入台架状态的第一轮锁存起点轮角与航向。之后只推进当前直行，避免每毫秒重置起点。
            // 直行中第二次按下 USER KEY 会请求减速停止。
            // 只在从待机进入台架动作的那一轮记录起点。
            if (prev_state == MISSION_PRE_MATCH && !Straight_Drive.Is_Running())
            {
                Straight_Drive.Start(angle, speed, heading, now_ms);  // 用本轮编码器、轮速和航向初始化 1 米直行动作。
            }
            else if (button_pressed && Straight_Drive.Is_Running())  // 台架正在行驶时再按一次，进入减速停车。
            {
                Straight_Drive.Request_Stop(now_ms);  // 让台架控制器按停车斜坡开始减速。
            }
            torque = Straight_Drive.Update(angle, speed, heading, yaw_rate, now_ms);  // 计算本轮台架控制器给两侧的扭矩。
        }
        else  // 正方形与比赛动作共用定距、定角底盘控制器。
        {
            Straight_Drive.Stop();  // 结束任何残留的台架直行状态。
            bool motion_started = true;  // 记录本轮速度、定距或定角指令是否被底盘接受。
            switch (cmd.drive_action)  // 根据状态机发出的动作码选择控制接口。
            {
            case DRIVE_ACTION_VELOCITY:  // 速度控制用于连续前进、跟踪转弯或原地扫描。
                // 视觉跟踪会给前向速度和转向速度。前向速度为零时，只进行原地旋转。
                // 下发前向速度和航向角速度。
                motion_started = Chassis_Drive.Set_Velocity(cmd.linear_mps, cmd.angular_rad_s, speed, now_ms);
                break;  // 完成速度命令分支后退出 switch。
            case DRIVE_ACTION_START_DISTANCE:  // 定距动作以编码器和航向为起点执行。
                // 用本轮编码器角度和航向作为起点，距离单位为米。负值是倒退。
                // 传入有符号距离、速度上限及本轮起始反馈。
                motion_started = Chassis_Drive.Start_Distance(cmd.distance_m, cmd.speed_mps, angle, speed, heading,
                                                               now_ms, cmd.motion_timeout_ms);
                break;  // 退出定距命令分支。
            case DRIVE_ACTION_START_TURN:  // 定角动作使用相对转角。
                // delta_yaw_rad 是相对本轮航向的转角，正值为左转。底盘用 IMU 闭环跟踪。
                // 传入目标转角、角速度上限、轮速和当前航向。
                motion_started = Chassis_Drive.Start_Turn(cmd.delta_yaw_rad, cmd.angular_rad_s, speed, heading,
                                                           now_ms, cmd.motion_timeout_ms);
                break;  // 退出定角命令分支。
            case DRIVE_ACTION_SOFT_STOP:  // 软停车让轮速目标逐步降为零。
                // 沿轮速斜坡减速，后续轮次继续更新底盘，直到停稳条件满足。
                Chassis_Drive.Request_Stop(now_ms);  // 请求从当前速度开始减速。
                break;  // 本轮不再分发其他动作。
            case DRIVE_ACTION_EMERGENCY_STOP:  // 紧急停车动作立即退出当前运动。
            case DRIVE_ACTION_IDLE:  // 空闲状态也清除底盘运动指令。
                // 取消运动并清空扭矩目标。是否真正停稳另靠两路反馈确认。
                Chassis_Drive.Emergency_Stop();  // 让比赛底盘进入零扭矩状态。
                break;  // 退出立即停车分支。
            case DRIVE_ACTION_KEEP:  // KEEP 继续先前启动的动作。
            default:  // 其他动作码在此也不重新提交运动目标。
                // 继续执行上一轮启动的定距或转向，避免反复记录动作起点。
                break;  // 保留控制器的当前动作，继续执行周期更新。
            }
            if (is_bench_mode && !motion_started)  // 台架动作被底盘拒绝时清除旧指令。
            {
                Remote_Drive.Disarm();
                Chassis_Drive.Emergency_Stop();
            }
            // 根据当前模式和反馈，计算本毫秒双轮目标扭矩。
            torque = Chassis_Drive.Update(angle, speed, heading, yaw_rate, now_ms);
        }

        // 底盘扭矩以车体前进为正，发给电调前按各自安装方向转换正负。
        for (uint8_t i = 0; i < 2; ++i)  // 逐个把扭矩写入右轮和左轮的电调驱动。
        {
            M2006[i].Set_Target_Torque(M2006_Direction[i] * torque[i]);  // 按电机实物安装方向恢复扭矩符号。
            M2006[i].TIM_Calculate_PeriodElapsedCallback();  // 让电调驱动将轮端扭矩换算为 CAN 电流负载。
        }

        // 发送前再看 CAN1 是否已离线，保留前面识别到的离线状态。
        bool can1_bus_off_now = can1_bus_off || CAN_Consume_Bus_Off(&hfdcan1);
        // 同样复查 CAN2，避免使用刚过期的总线状态。
        bool can2_bus_off_now = can2_bus_off || CAN_Consume_Bus_Off(&hfdcan2);
        bool can1_submitted = false;  // 记录 CAN1 本轮是否成功申请发送。
        bool can2_submitted = false;  // 记录 CAN2 本轮是否成功申请发送。
        uint8_t can1_status = HAL_OK;  // 默认 CAN1 未出现 HAL 发送错误，实际入队由单独标志记录。
        uint8_t can2_status = HAL_OK;  // 默认 CAN2 未出现 HAL 发送错误，实际入队由单独标志记录。

        if (!can1_bus_off_now && !can2_bus_off_now)  // 两路均在线时才尝试正常下发指令。
        {
            if (can1_ready)  // 右轮总线已腾出发送位置时发 CAN1。
            {
                // 将右轮的 8 字节电流命令按 0x200 ID 申请发送。
                can1_status = CAN_Transmit_Data(&hfdcan1, 0x200, CAN1_0x200_Tx_Data, FDCAN_DLC_BYTES_8);
                can1_submitted = (can1_status == HAL_OK);  // 保存右轮指令是否成功入队。
            }
            // CAN1 入队后再读两条总线。任一路刚进入 Bus-Off 时，暂停投递 CAN2 的原扭矩指令。
            // CAN1 投递之后，再确认 CAN1 是否离线。
            can1_bus_off_now = can1_bus_off_now || CAN_Consume_Bus_Off(&hfdcan1);
            // 同一时点复查 CAN2，避免给仍健康的一侧继续发原扭矩。
            can2_bus_off_now = can2_bus_off_now || CAN_Consume_Bus_Off(&hfdcan2);
            // 两路仍在线、CAN1 没报发送错误且 CAN2 就绪时发左轮。
            if (!can1_bus_off_now && !can2_bus_off_now && can1_status == HAL_OK && can2_ready)
            {
                // 将左轮的 8 字节电流命令按 0x200 ID 申请发送。
                can2_status = CAN_Transmit_Data(&hfdcan2, 0x200, CAN2_0x200_Tx_Data, FDCAN_DLC_BYTES_8);
                can2_submitted = (can2_status == HAL_OK);  // 保存左轮指令是否成功入队。
            }
        }
        else if (can_bus_off)  // 若计算扭矩前就已发现离线，本轮已得到零扭矩，可向健康一侧发送。
        {
            // 若计算扭矩前已经识别到 Bus-Off，上面的就绪检查已令扭矩为零，
            // 此时可给健康总线上的电调发送零扭矩。若在计算后才发现故障，
            // 发送缓冲里仍可能是原指令，要等下面的故障清理重新生成零扭矩帧。
            if (can1_ready && !can1_bus_off_now)  // 右轮总线在线且可用时才发送零扭矩。
            {
                // 在 CAN1 发已经生成的零扭矩负载。
                can1_status = CAN_Transmit_Data(&hfdcan1, 0x200, CAN1_0x200_Tx_Data, FDCAN_DLC_BYTES_8);
                can1_submitted = (can1_status == HAL_OK);  // 记录 CAN1 零扭矩请求是否入队。
            }
            if (can2_ready && !can2_bus_off_now)  // 左轮总线在线且可用时才发送零扭矩。
            {
                // 在 CAN2 发已经生成的零扭矩负载。
                can2_status = CAN_Transmit_Data(&hfdcan2, 0x200, CAN2_0x200_Tx_Data, FDCAN_DLC_BYTES_8);
                can2_submitted = (can2_status == HAL_OK);  // 记录 CAN2 零扭矩请求是否入队。
            }
        }

        // 两次投递都结束后再检查一次总线，以捕捉第二条发送请求期间出现的 Bus-Off。
        // 两次入队处理结束后，再读 CAN1 的离线状态。
        can1_bus_off_now = can1_bus_off_now || CAN_Consume_Bus_Off(&hfdcan1);
        can2_bus_off_now = can2_bus_off_now || CAN_Consume_Bus_Off(&hfdcan2);  // 再读 CAN2 的离线状态。
        // 识别本轮计算扭矩时尚未发生、随后才发现的离线。
        const bool late_bus_off = !can_bus_off && (can1_bus_off_now || can2_bus_off_now);
        can1_bus_off = can1_bus_off_now;  // 用最新结果更新 CAN1 状态。
        can2_bus_off = can2_bus_off_now;  // 用最新结果更新 CAN2 状态。
        can_bus_off = can1_bus_off || can2_bus_off;  // 合并两路到最终 CAN 故障条件。
        const bool can_tx_ok = (can1_status == HAL_OK && can2_status == HAL_OK);  // 检查两路是否都没有返回发送错误。
        if (!can_tx_ok || late_bus_off)  // HAL 发送错误或晚发现的 Bus-Off 要进入故障处理。
        {
            Remote_Drive.Disarm();
            // CAN 发送失败或提交窗口内发生 Bus-Off：立即取消在途请求、撤销未提交发车或锁停任务，并在健康总线上补发零扭矩。
            Standstill_Zero_Tx_Armed[0] = Standstill_Zero_Tx_Armed[1] = false;  // 撤销当前的停车命令跟踪。
            // 清掉已发送的标志，避免复用这轮记录。
            Standstill_Zero_Tx_Occurred[0] = Standstill_Zero_Tx_Occurred[1] = false;
            Can_Tx_Fault_Event_Seq = Can_Tx_Fault_Event_Seq + 1U;  // 把这次发送故障纳入待发遥测。
            ready = false;  // 修正本轮硬件就绪结果。
            can_launch_commit = false;  // 撤销本轮发车就绪标志。
            Straight_Drive.Stop();  // 关闭台架直行控制器。
            Chassis_Drive.Emergency_Stop();  // 立即停止比赛底盘控制器。

            // 查 CAN1 最近的发送缓冲位。
            const uint32_t pending_buf1 = HAL_FDCAN_GetLatestTxFifoQRequestBuffer(&hfdcan1);
            // 只有确实存在且仍待发的请求才可撤销。
            if (pending_buf1 != 0U && HAL_FDCAN_IsTxBufferMessagePending(&hfdcan1, pending_buf1))
            {
                HAL_FDCAN_AbortTxRequest(&hfdcan1, pending_buf1);  // 尝试撤销 CAN1 的旧扭矩指令。
            }
            // 查 CAN2 最近的发送缓冲位。
            const uint32_t pending_buf2 = HAL_FDCAN_GetLatestTxFifoQRequestBuffer(&hfdcan2);
            // 只在 CAN2 确实有待发请求时进行撤销。
            if (pending_buf2 != 0U && HAL_FDCAN_IsTxBufferMessagePending(&hfdcan2, pending_buf2))
            {
                HAL_FDCAN_AbortTxRequest(&hfdcan2, pending_buf2);  // 尝试撤销 CAN2 的旧扭矩指令。
            }

            // 发车提交失败时，区分是否已有非零命令进入健康总线的发送队列。
            // 该标志让状态机决定能否退回待机，或需要锁停以防部分电机已经动作。
            const bool nonzero_submitted_to_healthy =  // 记录是否存在已向健康总线入队的非零扭矩。
                (torque[0] != 0.0f && can1_submitted && !can1_bus_off) ||  // 检查右轮的指令、入队状态和总线状态。
                (torque[1] != 0.0f && can2_submitted && !can2_bus_off);  // 左轮满足条件也代表可能已有部分动作。
            // 比较前后状态，判断是不是刚离开待机尝试发车。
            if (prev_state == MISSION_PRE_MATCH && Rescue_Mission.Get_State() != MISSION_PRE_MATCH)
            {
                // 依据是否可能下发过非零扭矩决定退回待机或锁停。
                Rescue_Mission.Abort_Failed_Launch(now_ms, nonzero_submitted_to_healthy);
            }
            else  // 对其他阶段的发送故障按运行中故障处理。
            {
                Rescue_Mission.Fault_Stop(now_ms);  // 将故障停车事件交给状态机。
            }
            torque = {0.0f, 0.0f};  // 本轮后续使用零扭矩状态。
            for (uint8_t i = 0; i < 2; ++i)  // 逐个重新生成两侧电调负载。
            {
                M2006[i].Set_Target_Torque(0.0f);  // 将当前侧的扭矩目标归零。
                M2006[i].TIM_Calculate_PeriodElapsedCallback();  // 按零扭矩重新打包 CAN 发送数据。
            }
            const bool can1_zero_ok = !can1_bus_off && Drive_Tx_Ready(hfdcan1);  // 判断 CAN1 还能否接收一条零输出指令。
            const bool can2_zero_ok = !can2_bus_off && Drive_Tx_Ready(hfdcan2);  // 判断 CAN2 还能否接收一条零输出指令。
            if (can1_status == HAL_OK && can1_zero_ok)  // CAN1 此前未返回错误且仍可用时，尝试补零。
            {
                // 对右轮发送重新生成的零扭矩帧。
                CAN_Transmit_Data(&hfdcan1, 0x200, CAN1_0x200_Tx_Data, FDCAN_DLC_BYTES_8);
            }
            if (can2_status == HAL_OK && can2_zero_ok)  // CAN2 此前未返回错误且仍可用时，尝试补零。
            {
                // 对左轮发送重新生成的零扭矩帧。
                CAN_Transmit_Data(&hfdcan2, 0x200, CAN2_0x200_Tx_Data, FDCAN_DLC_BYTES_8);
            }
        }

        // 停稳确认先跟踪两条指定的零扭矩帧。两条都应有成功发送标记，
        // 且 CAN1、CAN2 的接收 FIFO0 均已清空，才能记录用于停稳判断的反馈边界。
        // 即使接收中断被延迟，先前排队的轮速反馈也不会被误当成停车后的新样本。
        if (!can_bus_off && can_tx_ok && can1_ready && can2_ready &&  // 本轮两路在线且发送条件满足，才可能登记停稳边界。
            torque[0] == 0.0f && torque[1] == 0.0f &&  // 要求两个扭矩命令都为零。
            Rescue_Mission.Is_Standstill_Gate_Pending_Boundary())  // 状态机也必须正在等待零扭矩发送后的边界。
        {
            for (uint8_t i = 0; i < 2; ++i)  // 按左右轮分别跟踪零扭矩帧。
            {
                FDCAN_HandleTypeDef &can = (i == 0U) ? hfdcan1 : hfdcan2;  // 选择该轮所用的 CAN 外设。
                if (!Standstill_Zero_Tx_Armed[i])  // 只有没有在跟踪本侧缓冲时才登记新请求。
                {
                    const uint32_t buf = HAL_FDCAN_GetLatestTxFifoQRequestBuffer(&can);  // 读取本侧最近一次发送缓冲位置。
                    if (buf != 0U)  // 缓冲位非零表示有有效请求可跟踪。
                    {
                        Standstill_Zero_Tx_Buffer[i] = buf;  // 保存零扭矩帧所在的硬件缓冲位。
                        Standstill_Zero_Tx_Armed[i] = true;  // 开始跟踪这条请求。
                        Standstill_Zero_Tx_Occurred[i] = false;  // 新登记的请求尚未确认发出。
                    }
                }
                if (Standstill_Zero_Tx_Armed[i] && !Standstill_Zero_Tx_Occurred[i])  // 对已登记且未确认的请求查询硬件。
                {
                    // 通过发送完成标志判断该请求是否真正发出。
                    if (CAN_Is_Tx_Buffer_Occurred(&can, Standstill_Zero_Tx_Buffer[i]))
                    {
                        Standstill_Zero_Tx_Occurred[i] = true;  // 记下这侧的零扭矩帧已发出。
                    }
                    // 请求不再待发却没有完成标志时，按未发出处理。
                    else if (!HAL_FDCAN_IsTxBufferMessagePending(&can, Standstill_Zero_Tx_Buffer[i]))
                    {
                        Standstill_Zero_Tx_Armed[i] = false;  // 取消该缓冲跟踪，等下一条可登记的请求。
                    }
                }
            }
            // CAN1 必须有对应零扭矩帧的发送完成记录。
            if (Standstill_Zero_Tx_Armed[0] && Standstill_Zero_Tx_Occurred[0] &&
                Standstill_Zero_Tx_Armed[1] && Standstill_Zero_Tx_Occurred[1] &&  // CAN2 也必须有完成记录。
                // 两路接收 FIFO 都空后，才可划定新反馈边界。
                CAN_Is_Rx_Fifo0_Empty(&hfdcan1) && CAN_Is_Rx_Fifo0_Empty(&hfdcan2))
            {
                // 读取这一刻双轮的反馈帧序号。
                const uint32_t post_stop_seq[2] = {M2006_Feedback_Seq[0], M2006_Feedback_Seq[1]};
                // 同时读取双轮最近一帧的时间。
                const uint32_t post_stop_ms[2] = {M2006_Last_Feedback_Ms[0], M2006_Last_Feedback_Ms[1]};
                // 交给状态机，之后还要等待双轮新样本确认静止。
                Rescue_Mission.Latch_Standstill_Boundary(post_stop_seq, post_stop_ms);
                Standstill_Zero_Tx_Armed[0] = Standstill_Zero_Tx_Armed[1] = false;  // 清理两路正在跟踪的请求。
                Standstill_Zero_Tx_Occurred[0] = Standstill_Zero_Tx_Occurred[1] = false;  // 清理发送完成记录。
            }
        }
        else if (!Rescue_Mission.Is_Standstill_Gate_Pending_Boundary())  // 状态机已经不再等待边界时收尾。
        {
            Standstill_Zero_Tx_Armed[0] = Standstill_Zero_Tx_Armed[1] = false;  // 放弃过期的零扭矩帧跟踪。
            Standstill_Zero_Tx_Occurred[0] = Standstill_Zero_Tx_Occurred[1] = false;  // 放弃过期的发送完成状态。
        }

        // 发布灯光颜色与遥测快照，与本周期决策及 CAN 入队保持同一原子快照。
        Struct_Rescue_Telemetry tel{};  // 建立同一周期的遥测结构。
        tel.uptime_ms = now_ms;  // 用本轮毫秒时刻填入系统运行时间。
        tel.match_elapsed_ms = Rescue_Mission.Get_Match_Elapsed_Ms(now_ms);  // 取得比赛累计用时，单位毫秒。
        tel.mission_state = static_cast<uint8_t>(Rescue_Mission.Get_State());  // 将比赛阶段转换成协议中的单字节编号。
        tel.team = Rescue_Mission.Get_Team();  // 记录状态机已采纳的队色。
        tel.start_zone = Rescue_Mission.Get_Start_Zone();  // 记录状态机已采纳的出发区。
        tel.run_mode = Rescue_Mission.Get_Run_Mode();  // 记录当前台架或比赛模式。

        // 本轮及当前 UART 都健康才报告正常接收。
        const bool pub_rx_ok = uart_rx_healthy && UART_Is_Rx_Healthy(&huart1) &&
                               !UART_Is_Rx_Fault_Latched(&huart1) &&  // 永久接收故障使串口健康标志失效。
                               // 发布前还要确认没有出现新的接收缓冲溢出。
                               (Vision_Rx_Overflow_Count == Last_Vision_Rx_Overflow_Count);
        // 把本轮最终的开合杆目标换算成脉宽，供到位标志判断。
        const uint16_t pub_gate_us = Rescue_Mission.Is_Gate_Closed_Cmd() ? Gate_Closed_Us : Gate_Open_Us;
        // 把本轮最终的相机视角目标换算成脉宽。
        const uint16_t pub_pitch_us = Rescue_Mission.Is_Camera_Near_Cmd() ? Pitch_Near_Us : Pitch_Far_Us;
        uint16_t status_flags = 0U;  // 从零开始组装本轮遥测的正常状态位。
        // 比赛配置已锁定时通知相机禁用赛前设置。
        if (Rescue_Mission.Is_Config_Locked()) { status_flags |= TEL_FLAG_CONFIG_LOCKED; }
        if (battery_ready) { status_flags |= TEL_FLAG_BATTERY_OK; }  // 有效电池条件满足时置位电池就绪标志。
        if (attitude_fresh) { status_flags |= TEL_FLAG_IMU_OK; }  // 姿态数据当前有效时置位 IMU 正常标志。
        if (feedback_fresh) { status_flags |= TEL_FLAG_MOTORS_OK; }  // 双轮反馈都有效时置位电机反馈正常标志。
        // 最新视觉未超时且串口健康时，标记视觉当前可用。
        if (Rescue_Mission.Is_Vision_Fresh(now_ms) && pub_rx_ok) { status_flags |= TEL_FLAG_VISION_FRESH; }
        // 首次绿色物资已交付时上报解锁状态。
        if (Rescue_Mission.Is_First_Green_Unlocked()) { status_flags |= TEL_FLAG_FIRST_GREEN_UNLOCKED; }
        if (Rescue_Mission.Is_Gate_Closed_Cmd()) { status_flags |= TEL_FLAG_GATE_CLOSED; }  // 上报倒 L 杆的闭合目标。
        // 只有舵机可用、已稳定且位置目标匹配时，才报告开合杆到位。
        if (servos_ready_commit && Gate_Servo.Is_Settled() && Gate_Servo.Get_Target_Us() == pub_gate_us)
        {
            status_flags |= TEL_FLAG_GATE_SETTLED;  // 将倒 L 杆到位写入状态位。
        }
        // 上报相机当前是否被命令到近视位。
        if (Rescue_Mission.Is_Camera_Near_Cmd()) { status_flags |= TEL_FLAG_CAMERA_NEAR; }
        // 同时满足软件稳定和目标脉宽一致时确认相机到位。
        if (servos_ready_commit && Pitch_Servo.Is_Settled() && Pitch_Servo.Get_Target_Us() == pub_pitch_us)
        {
            status_flags |= TEL_FLAG_CAMERA_SETTLED;  // 将相机到位写入状态位。
        }
        if (Chassis_Drive.Is_Stalled()) { status_flags |= TEL_FLAG_STALLED; }  // 上报底盘控制器检测到的堵转状态。
        // 上报 MaixCAM 心跳是否仍在有效窗口。
        if (Rescue_Mission.Is_Link_Alive(now_ms)) { status_flags |= TEL_FLAG_LINK_ALIVE; }
        // 上报本趟是否运送橘色伤员。
        if (Rescue_Mission.Is_Carrying_Casualty()) { status_flags |= TEL_FLAG_CARRYING_CASUALTY; }
        if (Rescue_Mission.Is_Drop_Pushing()) { status_flags |= TEL_FLAG_DROP_PUSHING; }  // 上报车辆是否已进入卸货推进。
        // 只在对应动作的软件到位条件成立时广播代号。MaixCAM 排空旧图像后回传这个代号，
        // 让状态机能区分赛前远视、闭杆复核和开杆推货各阶段的确认帧。
        uint8_t active_settle_gen = 0U;  // 默认不广播舵机到位代号。
        if (Rescue_Mission.Get_State() == MISSION_PRE_MATCH &&  // 赛前握手使用专门的远视到位代号。
            !Rescue_Mission.Is_Gate_Closed_Cmd() && !Rescue_Mission.Is_Camera_Near_Cmd() &&  // 要求目标为开杆且相机远视。
            (status_flags & TEL_FLAG_GATE_SETTLED) != 0U &&  // 开合杆还必须达到本次目标。
            (status_flags & TEL_FLAG_CAMERA_SETTLED) != 0U)  // 相机也必须达到当前远视目标。
        {
            active_settle_gen = Rescue_Mission.Get_Pre_Match_Settle_Gen();  // 取赛前这次开杆和远视到位的代号。
        }
        else if (Rescue_Mission.Get_State() == MISSION_CLOSE_GATE_VERIFY &&  // 闭杆复核阶段使用本次闭杆代号。
                 // 要求目标为闭杆且相机近视。
                 Rescue_Mission.Is_Gate_Closed_Cmd() && Rescue_Mission.Is_Camera_Near_Cmd() &&
                 (status_flags & TEL_FLAG_GATE_SETTLED) != 0U &&  // 闭杆到位标志必须有效。
                 (status_flags & TEL_FLAG_CAMERA_SETTLED) != 0U)  // 近视到位标志也必须有效。
        {
            active_settle_gen = Rescue_Mission.Get_Gate_Close_Settle_Gen();  // 读取当前闭杆确认代号。
        }
        else if (Rescue_Mission.Get_State() == MISSION_DROP_OPEN_AND_PUSH &&  // 开杆推货阶段可发布本次开杆代号。
                 !Rescue_Mission.Is_Drop_Pushing() &&  // 仅在尚未开始推货前发布。
                 // 要求倒 L 杆目标为打开、相机目标为近视。
                 !Rescue_Mission.Is_Gate_Closed_Cmd() && Rescue_Mission.Is_Camera_Near_Cmd() &&
                 (status_flags & TEL_FLAG_GATE_SETTLED) != 0U &&  // 开合杆必须已到打开目标。
                 (status_flags & TEL_FLAG_CAMERA_SETTLED) != 0U)  // 相机必须已到近视目标。
        {
            active_settle_gen = Rescue_Mission.Get_Gate_Open_Settle_Gen();  // 读取本次卸货开杆的确认代号。
        }
        // 把代号的低两位写入遥测预留位置。
        status_flags |= static_cast<uint16_t>((active_settle_gen & 0x3U) << TEL_FLAG_SETTLE_GEN_SHIFT);
        tel.status_flags = status_flags;  // 将本轮计算出的状态位写进遥测。

        // 即便故障已恢复，仍保留尚未成功发出的瞬态告警，避免两次遥测之间的短故障漏报。
        // 比较已发生和已发出的 UART 故障序号。
        const bool rx_diag_pending = (Uart_Rx_Fault_Event_Seq != Uart_Rx_Fault_Reported_Seq);
        // 比较已发生和已发出的 CAN 故障序号。
        const bool can_diag_pending = (Can_Tx_Fault_Event_Seq != Can_Tx_Fault_Reported_Seq);
        uint16_t fault_flags = 0U;  // 从零开始组装本轮遥测的故障码。
        if (!battery_ready) { fault_flags |= FAULT_FLAG_BATTERY; }  // 电池不可用时置电池告警位。
        if (!feedback_fresh) { fault_flags |= FAULT_FLAG_MOTOR_TIMEOUT; }  // 任一轮反馈过期或缺失时置电机告警位。
        if (!attitude_fresh) { fault_flags |= FAULT_FLAG_IMU_TIMEOUT; }  // 姿态数据不可用时置 IMU 告警位。
        // CAN 不就绪、发送失败、离线或有待报告故障时应上报警告。
        if (!can1_ready || !can2_ready || !can_tx_ok || can_bus_off || can_diag_pending)
        {
            fault_flags |= FAULT_FLAG_CAN_TX;  // 写入 CAN 发送告警位。
        }
        // 视觉有效条件不满足时写入视觉超时告警。
        if (!Rescue_Mission.Is_Vision_Fresh(now_ms)) { fault_flags |= FAULT_FLAG_VISION_TIMEOUT; }
        if (Servos_Fault_Latched) { fault_flags |= FAULT_FLAG_SERVO; }  // 舵机故障已锁存时写入舵机告警。
        // UART 异常或有尚未上报的事件时写入接收告警。
        if (uart_rx_perm_fault || !pub_rx_ok || rx_diag_pending) { fault_flags |= FAULT_FLAG_UART_RX; }
        tel.fault_flags = fault_flags;  // 保存本轮完整的故障位组合。

        // 串口报文使用定长整数。电压换算成毫伏，航向用百分之一度，速度用 mm/s 和 mrad/s。
        tel.battery_mv = (pack_voltage > 0.0f && std::isfinite(pack_voltage))  // 正且有限的电池包电压才可转换成协议字段。
                             // 从伏换算成毫伏，并限制在 16 位无符号范围。
                             ? static_cast<uint16_t>(std::min(65535.0f, pack_voltage * 1000.0f))
                             : 0U;  // 电压无效时以 0 mV 传输。
        tel.yaw_cdeg = Wrap_Heading_Cdeg(heading);  // 将累计航向包装成单圈内的百分之一度。
        // 根据双轮速度估算车体线速度，再换成毫米每秒。
        const float lin_mm_s = Chassis_Drive.Get_Linear_Speed_Mps(speed) * 1000.0f;
        // 根据双轮速度差估算车体角速度，再换成毫弧度每秒。
        const float ang_mrad_s = Chassis_Drive.Get_Angular_Speed_Rad_S(speed) * 1000.0f;
        // 舍入并限幅，把线速度写入有符号协议字段。
        tel.vx_mm_s = static_cast<int16_t>(std::clamp(std::lround(lin_mm_s), -32000L, 32000L));
        // 舍入并限幅，把角速度写入有符号协议字段。
        tel.omega_mrad_s = static_cast<int16_t>(std::clamp(std::lround(ang_mrad_s), -32000L, 32000L));
        tel.delivered_green = Rescue_Mission.Get_Delivered_Green();  // 写入状态机累计确认的绿色物资交付量。
        tel.delivered_black = Rescue_Mission.Get_Delivered_Black();  // 写入状态机累计确认的黑色物资交付量。
        tel.delivered_orange = Rescue_Mission.Get_Delivered_Orange();  // 写入状态机累计确认的橘色伤员交付量。
        tel.max_materials_per_trip = Rescue_Mission.Get_Max_Materials_Per_Trip();  // 写入当前设定的每趟物资上限。

        const Struct_WS2812_Color led =  // 基于本轮已经提交的结果选择下一次灯色。
            // 比赛模式显示就绪还要求接收健康，台架则使用硬件就绪状态。
            Compute_Status_LED(battery_ready, ready && (is_bench_mode || pub_rx_ok), now_ms);
        Status_LED_Color = led;  // 发布完整的 RGB 值供状态任务读取。
        Telemetry_Snapshot = tel;  // 发布整帧遥测快照供状态任务编码。
        Telemetry_Snapshot_Rx_Seq = Uart_Rx_Fault_Event_Seq;  // 保存与本帧对应的 UART 接收故障序号。
        Telemetry_Snapshot_Can_Seq = Can_Tx_Fault_Event_Seq;  // 保存与本帧对应的 CAN 发送故障序号。
        __set_PRIMASK(commit_mask);  // 恢复进入整车提交区之前的中断状态。
    }
    if (reset_parser_after_commit)  // 串口故障或赛前视觉边界变化时执行解析器清理。
    {
        // 环形缓冲的读取边界已经在关中断区内更新，解析器清理留到恢复中断后。
        Vision_Parser.Reset();  // 清除旧帧，后续字节从帧头重新解析。
    }
    Drive_Notify_Buzzer(can_launch_commit, cmd.launch_rejected_cue, now_ms);  // 依据本轮发车就绪和拒绝标志更新蜂鸣器。
}

// USART1 发送结束或失败时释放在途记录。完整发出的帧才确认其中记录的故障序号，
// 帧发送期间新增的故障仍由后续遥测报告。
static void Telemetry_Uart_Tx_Callback(bool completed)  // 回调参数说明此前的 UART 遥测是否完整发送成功。
{
    const uint32_t irq_state = __get_PRIMASK();  // 保存进入回调时原有的 PRIMASK。
    __disable_irq();  // 屏蔽中断以更新在途诊断记录。
    if (Telemetry_Tx_In_Flight)  // 只有当前确实记录了一帧在途遥测才更新状态。
    {
        if (completed)  // 发送失败只释放记录，成功才确认故障已被发出。
        {
            if (Telemetry_Tx_Ack_Rx)  // 本帧须带有 UART 接收告警才确认其序号。
            {
                Uart_Rx_Fault_Reported_Seq = Telemetry_Tx_In_Flight_Rx_Seq;  // 用在途帧的 UART 事件序号更新已发记录。
            }
            if (Telemetry_Tx_Ack_Can)  // 本帧须带有 CAN 告警才确认其序号。
            {
                Can_Tx_Fault_Reported_Seq = Telemetry_Tx_In_Flight_Can_Seq;  // 用在途帧的 CAN 事件序号更新已发记录。
            }
        }
        Telemetry_Tx_In_Flight = false;  // 本次发送结束，释放在途标志。
        Telemetry_Tx_Ack_Rx = false;  // 清除本帧携带 UART 告警的状态。
        Telemetry_Tx_Ack_Can = false;  // 清除本帧携带 CAN 告警的状态。
    }
    __set_PRIMASK(irq_state);  // 恢复进入回调前的中断状态。
}

// statusTask 从 controlTask 读出同一周期的遥测快照，再打包到静态缓冲。
// DMA 占用 USART1 时跳过本次发送，保留正在发出的缓冲内容。
static bool Telemetry_Service_Tx()  // 状态任务定期调用，尝试异步发出最新遥测。
{
    if (huart1.gState != HAL_UART_STATE_READY)  // UART 发送仍忙时保留缓冲，跳过本次发送。
    {
        return false;  // 报告本次没有启动新的遥测 DMA。
    }
    const uint32_t irq_state = __get_PRIMASK();  // 保存拷贝遥测快照前的 PRIMASK。
    __disable_irq();  // 屏蔽中断以成组获取遥测和它的故障序号。
    // 若先前在途 DMA 未走完成回调便回到 READY（例如中途错误或被中止），丢弃未完成记录且不确认诊断。
    Telemetry_Tx_In_Flight = false;  // UART 已就绪，释放上一次可能残留的在途标记。
    Telemetry_Tx_Ack_Rx = false;  // 清除上一次发送的 UART 告警确认标志。
    Telemetry_Tx_Ack_Can = false;  // 清除上一次发送的 CAN 告警确认标志。
    const Struct_Rescue_Telemetry tel = Telemetry_Snapshot;  // 复制本轮可读的最近一次完整遥测。
    const uint32_t rx_seq_seen = Telemetry_Snapshot_Rx_Seq;  // 连同快照一起复制其中的 UART 事件序号。
    const uint32_t can_seq_seen = Telemetry_Snapshot_Can_Seq;  // 连同快照一起复制其中的 CAN 事件序号。
    __set_PRIMASK(irq_state);  // 拿到快照后恢复中断，使编码在临界区外执行。

    const size_t len = Rescue_Encode_Telemetry(  // 将快照编码成带帧头和校验的串口报文。
        // 分配新的序号，将字节写到静态 DMA 发送缓冲内。
        Telemetry_Tx_Seq++, tel, Telemetry_Tx_Buffer, sizeof(Telemetry_Tx_Buffer));
    if (len == 0U)  // 编码返回零字节时没有可发送的帧。
    {
        return false;  // 报告本轮无法启动发送。
    }
    // 编码期间允许其他任务运行，启动 DMA 前再检查串口，并把在途序号与发送请求一起提交。
    const uint32_t arm_mask = __get_PRIMASK();  // 保存准备启动发送 DMA 前的 PRIMASK。
    __disable_irq();  // 让写入在途记录和提交发送请求连续完成。
    if (huart1.gState != HAL_UART_STATE_READY)  // 编码后再检查 UART 发送端是否仍空闲。
    {
        __set_PRIMASK(arm_mask);  // UART 已忙时先恢复中断状态。
        return false;  // 留到下一次遥测周期再尝试。
    }
    Telemetry_Tx_In_Flight = true;  // 建立本次在途记录，供完成回调查找。
    Telemetry_Tx_Ack_Rx = ((tel.fault_flags & FAULT_FLAG_UART_RX) != 0U);  // 记录当前帧是否包含 UART 告警。
    Telemetry_Tx_Ack_Can = ((tel.fault_flags & FAULT_FLAG_CAN_TX) != 0U);  // 记录当前帧是否包含 CAN 告警。
    Telemetry_Tx_In_Flight_Rx_Seq = rx_seq_seen;  // 保存当前帧携带的 UART 故障序号。
    Telemetry_Tx_In_Flight_Can_Seq = can_seq_seen;  // 保存当前帧携带的 CAN 故障序号。
    // 把编码后的静态缓冲提交给 UART DMA。
    const uint8_t tx_status = UART_Transmit_Data(&huart1, Telemetry_Tx_Buffer, static_cast<uint16_t>(len));
    if (tx_status != HAL_OK)  // 请求没有被接受时回滚刚登记的发送状态。
    {
        Telemetry_Tx_In_Flight = false;  // 清除未能成功提交的在途标记。
        Telemetry_Tx_Ack_Rx = false;  // 本次 UART 告警仍未报告。
        Telemetry_Tx_Ack_Can = false;  // 本次 CAN 告警仍未报告。
    }
    __set_PRIMASK(arm_mask);  // 恢复提交发送前的中断状态。
    return (tx_status == HAL_OK);  // 向调用者报告 HAL 是否接受发送。
}

/**
 * @brief 阻塞任务到下一个计划唤醒时刻，让其他任务可以运行。
 * @param wake_tick 上一次计划的唤醒 tick，调用后推进到本次计划时刻。
 * @param period 周期，单位是 RTOS tick。当前配置下 1 tick 等于 1 ms。
 * @details 已错过计划时刻时，先让出一个 tick，再从当前时间建立新的周期基准。
 */
static void Wait_For_Next_Period(uint32_t &wake_tick, uint32_t period)  // 按绝对 RTOS tick 安排任务的下一次唤醒。
{
    wake_tick += period;  // 在原计划时刻上累加周期，控制长期节拍漂移。
    if (osDelayUntil(wake_tick) != osOK)  // 延时到指定时刻，如果错过时刻则重新安排。
    {
        // 错过唤醒时刻时重新建立基准，避免接连补跑多轮并集中发送 CAN 指令。
        osDelay(1);  // 先让任务阻塞一个 tick，避免紧接着重发指令。
        wake_tick = osKernelGetTickCount();  // 以当前 RTOS tick 建立下一轮的调度基准。
    }
}

/**
 * @brief 上电初始化应用设备，由 main() 在启动 RTOS 调度前调用一次。
 * @details 启动时间戳定时器，绑定电机 CAN 和 MaixCAM 串口回调，配置舵机安全脉宽，
 * 最后初始化供电输出、指示灯和蜂鸣器，并启动电池 ADC DMA 采样。
 * 供电输出和舵机 PWM 初始关闭，控制任务根据电池采样结果开启允许的输出。
 */
void Task_Init()  // 上电初始化板级应用，调用一次后返回 main。
{
    // TIM5 时间戳供驱动计算经过时间，和 FreeRTOS 的周期 tick 分开。
    SYS_Timestamp.Init(&htim5);  // 将时间戳模块绑定到 TIM5。
    if (HAL_TIM_Base_Start_IT(&htim5) != HAL_OK) { Error_Handler(); }  // 启动 TIM5 的定时中断，失败则进入统一错误处理。

    M2006[0].Init(&hfdcan1, M2006_ID[0], Motor_DJI_Control_Method_TORQUE);  // 配置右轮电机在 CAN1 上按目标扭矩工作。
    M2006[1].Init(&hfdcan2, M2006_ID[1], Motor_DJI_Control_Method_TORQUE);  // 配置左轮电机在 CAN2 上按目标扭矩工作。
    CAN_Init(&hfdcan1, M2006_CAN1_RxCallback);  // 为 CAN1 绑定右轮反馈回调。
    CAN_Init(&hfdcan2, M2006_CAN2_RxCallback);  // 为 CAN2 绑定左轮反馈回调。

    // MaixCAM UART1 双向通信（115200 8N1，仅信号与共地，不跨接供电）。
    UART_Init(&huart1, Vision_Uart_RxCallback);  // 初始化 MaixCAM 串口并注册接收回调。
    UART_Set_Tx_Callback(&huart1, Telemetry_Uart_Tx_Callback);  // 注册 DMA 发送结束回调，用于确认遥测是否发出。

    SBUS_Init();  // 开始接收 PD2 上的 SBUS 信号。

    // 50 Hz 三线 PWM 舵机初始化（预装 50 Hz 周期与安全脉宽，但保持停波直到电池电压采样校验通过）。
    Servos_Started = false;  // 标记舵机尚未接到启用 PWM 的指令。
    Servos_Fault_Latched =  // 根据两路初始化结果决定是否锁存舵机故障。
        // 配置倒 L 杆的 TIM1 通道和初始脉宽，先不启动 PWM。
        !(Gate_Servo.Init(&htim1, TIM_CHANNEL_1, Gate_Servo_Config, false) &&
          // 前一路成功后再配置相机的 TIM2 通道，也保持停波。
          Pitch_Servo.Init(&htim2, TIM_CHANNEL_1, Pitch_Servo_Config, false));

    // 电池采样有效前关闭电调与外设供电；主控继续运行以显示低压/故障红灯。
    BSP_Power.Init(false, false, false);  // 上电先关闭两路 24 V 和受控 5 V 输出。
    SPI_Init(&hspi6, nullptr);  // 初始化供 WS2812 使用的 SPI6。
    BSP_WS2812.Init(255, 0, 0);  // 将状态灯的初始颜色设为纯红。
    BSP_Buzzer.Init();  // 初始化蜂鸣器输出通道。
    if (ADC_Init(&hadc1, ADC_BUFFER_SIZE) != HAL_OK)  // 启动 ADC1 电池电压 DMA 采样，检查 HAL 返回值。
    {
        Battery.Stop();  // 采样启动失败时锁存电池故障，供电保持受限。
    }

    // 标记初始化完成
    init_finished = true;  // 标记应用初始化流程已经执行完。
}

/**
 * @brief controlTask 的 1 ms 主循环，在三个应用任务中优先级最高。
 * @details 每轮先检查电池采样是否超时并刷新供电，再执行 Drive_Control()。
 * 完成一次控制后喂独立看门狗，通过绝对 tick 等待下一轮。
 */
void Task_Control_Run()  // 控制任务入口，持续运行 1 ms 的整车控制循环。
{
    // 任务周期和驱动延时按 1 tick = 1 ms 计算。时基不符合这个约定时进入故障处理。
    if (osKernelGetTickFreq() != 1000U) { Error_Handler(); }  // 检查任务节拍是否为 1 kHz，错误时进入故障处理。
    uint32_t wake_tick = osKernelGetTickCount();  // 用当前 FreeRTOS tick 初始化控制任务的唤醒基准。
    for (;;)  // 常驻循环，每轮更新供电、车辆控制和看门狗。
    {
        // 第一份有效采样之前电调供电保持关闭。运行后持续检查采样是否中断，
        // 出现故障时本轮就更新供电，再让 Drive_Control 处理运动状态。
        // ADC DMA 回调会更新电池对象，短暂屏蔽中断以用同一状态更新灯色和供电。
        const uint32_t irq_state = __get_PRIMASK();  // 保存进入供电临界区之前的 PRIMASK，离开时用于恢复。
        __disable_irq();  // 暂时屏蔽可屏蔽中断，避免 ADC 回调在本轮检查中途更新电池状态。
        Battery.Check_Timeout(HAL_GetTick());  // 用当前 HAL 毫秒 tick 检查电池采样是否超时，超时则更新故障状态。
        const bool battery_ready = Battery.Can_Run();  // 读取当前电池是否允许车辆运行，作为本轮供电条件。
        Battery_LED_Green = Battery.Get_LED_Green();  // 更新电量灯色使用的绿色分量，供后续合成状态灯颜色。
        BSP_Power.Set_DC24_0(battery_ready);  // 电池允许时打开第一路 24 V 输出，否则关闭。
        BSP_Power.Set_DC24_1(battery_ready);  // 电池允许时打开第二路 24 V 输出，否则关闭。
        BSP_Power.Set_DC5(battery_ready && Board_Enable_DC5_Rail);  // 电池允许且板载 5 V 输出配置已开启时，才打开受控 5 V。
        __set_PRIMASK(irq_state);  // 恢复保存的中断屏蔽状态，让 ADC 和其他中断继续按原状态运行。
        Drive_Control();  // 运行一次整车控制，处理按键、视觉、舵机和轮端扭矩。
        IWDG_Independent_Feed();  // 本轮控制执行完后喂独立看门狗，避免超时复位。
        Wait_For_Next_Period(wake_tick, 1U);  // 按绝对 tick 等待下一轮的 1 ms 周期，在等待时让其他任务运行。
    }
}

/**
 * @brief imuTask 的 1 ms 主循环，负责 BMI088 校准、采样和四元数 EKF 更新。
 * @details 初始化失败时阻塞 3 s 后重试。采样有效时发布累计航向、航向角速度、
 * 采样时间和静止标志，供控制任务做发车检查、航向纠偏和定角转向。
 */
void Task_Imu_Run()  // IMU 任务入口，持续负责校准、采样和发布姿态。
{
    uint32_t wake_tick = osKernelGetTickCount();  // 用当前 FreeRTOS tick 建立采样周期基准。
    for (;;)  // 在常驻循环中处理初始化和姿态更新。
    {
        if (!BMI088_Device.status.initialized)  // BMI088 还没有初始化成功时先尝试初始化。
        {
            if (!BMI088_Init())  // 调用驱动进行初始化和静止校准，检查是否成功。
            {
                // 校准失败后等待硬件恢复。osDelay 阻塞的是本 IMU 任务，
                // 期间控制任务仍能检查供电和反馈超时。
                osDelay(3000U);  // 失败后阻塞本任务约 3 s 再试。
                wake_tick = osKernelGetTickCount();  // 从等待结束的当前 tick 重新计算采样周期。
                continue;  // 跳到下一轮重新初始化，本轮没有姿态可发布。
            }
            wake_tick = osKernelGetTickCount();  // 初始化成功后以当前 tick 建立后续周期。
        }
        const bool valid = BMI088_Update();  // 读取传感器并执行本次姿态更新，保存有效标志。
        const auto &attitude = BMI088_Device.attitude;  // 取得本次驱动计算的姿态字段。
        const auto &rate = BMI088_Device.sample.gyro_radps;  // 读取本次采样的三轴角速度。
        // 三轴角速度的绝对值都小于 0.1 rad/s 才标记静止。航向使用跨圈累计值，
        // 这样直行纠偏和定角转向在经过一整圈边界时仍能比较前后角度。
        const bool quiet = valid && std::fabs(rate[0]) < 0.1f &&  // 静止要求采样有效且第一轴低于 0.1 rad/s。
                           std::fabs(rate[1]) < 0.1f && std::fabs(rate[2]) < 0.1f;  // 另外两轴也必须低于同一阈值。
        // 成组发布姿态和有效标志，避免控制任务读到跨帧数据。
        // 更新失败时清除有效标志，控制任务会将这组数据视为不可用。
        const uint32_t irq_state = __get_PRIMASK();  // 保存更新跨任务姿态快照之前的 PRIMASK。
        __disable_irq();  // 关中断，成组发布本次姿态数据。
        if (valid)  // 本次有效时才更新数值和时间戳。
        {
            // 将累计航向从度换成弧度，并按车体方向统一符号。
            Heading_Rad = Drive_Yaw_Sign * attitude.yawTotalAngle * BASIC_MATH_DEG_TO_RAD;
            Yaw_Rate_Rad_S = Drive_Yaw_Sign * attitude.yawSpeed;  // 按车体方向发布航向角速度，单位 rad/s。
            Attitude_Sample_Ms = HAL_GetTick();  // 记录这次有效更新的 HAL 毫秒时刻。
            Imu_Quiet = quiet;  // 发布本轮对车体是否静止的判断。
        }
        Attitude_Valid = valid;  // 更新姿态有效位，控制任务用它拒绝异常或过期结果。
        __set_PRIMASK(irq_state);  // 恢复更新姿态之前的中断屏蔽状态。
        Wait_For_Next_Period(wake_tick, 1U);  // 等待下一次 1 ms 采样周期。
    }
}

/**
 * @brief statusTask 的 10 ms 主循环，线程入口先初始化 USB CDC。
 * @details 每轮读取控制任务选好的灯色并刷新 WS2812，处理 USART1 和 UART5 的 RX DMA 恢复。
 * 每五轮尝试发送一次遥测，MaixCAM 用它显示电压、比赛阶段、交付计数和故障。
 */
void Task_Status_Run()  // 状态任务入口，常驻处理灯光、串口恢复和遥测。
{
    uint32_t wake_tick = osKernelGetTickCount();  // 以当前 FreeRTOS tick 作为 10 ms 循环的基准。
    uint8_t telemetry_div = 0U;  // 用计数器实现每五个状态周期发送一次遥测。
    for (;;)  // 进入状态任务的常驻循环。
    {
        // 控制任务可能在灯带刷新前发布新颜色。先在短临界区复制完整的 RGB，
        // 恢复中断后再调用 SPI 灯带驱动。
        const uint32_t irq_state = __get_PRIMASK();  // 保存拷贝 RGB 快照前的 PRIMASK。
        __disable_irq();  // 暂时屏蔽中断，防止三色分量来自不同控制周期。
        const Struct_WS2812_Color led = Status_LED_Color;  // 复制控制任务发布的完整 RGB 值。
        __set_PRIMASK(irq_state);  // 恢复中断，以便在临界区外刷新灯带。

        BSP_WS2812.Set_RGB(led.Red, led.Green, led.Blue);  // 将本轮颜色写入 WS2812 驱动缓冲。
        BSP_WS2812.TIM_10ms_Write_PeriodElapsedCallback();  // 触发本轮 WS2812 刷新。

        // 在非实时 10 ms 状态任务中执行 UART RX DMA 阻塞恢复，避免拖慢 1 ms 电机控制周期。
        (void)UART_Service_Rx_Recovery(&huart1);  // 在低优先级状态任务尝试处理 UART 接收 DMA 恢复。
        SBUS_Service();  // 处理 UART5 接收异常及遥控链路超时。

        // 5 个状态周期约 50 ms。串口正忙就跳过本次，之后发送新快照。
        // UART/CAN 的瞬态故障序号由 DMA 发送成功回调确认。
        if (++telemetry_div >= 5U)  // 五轮到达后尝试发送，正常调度下约每 50 ms 一次。
        {
            telemetry_div = 0U;  // 清零分频计数，开始等下一个发送时刻。
            (void)Telemetry_Service_Tx();  // 尝试上报最新遥测，UART 忙时允许跳过。
        }
        Wait_For_Next_Period(wake_tick, 10U);  // 让状态任务阻塞到下一个 10 ms 周期。
    }
}

// TIM5 计数溢出时扩展时间戳，使跨计数回绕的计时保持连续。
void Task_Timestamp_Overflow()  // TIM5 周期中断的任务层入口。
{
    SYS_Timestamp.TIM_3600s_PeriodElapsedCallback();  // 通知时间戳模块一次计数周期已经结束。
}

// DMA 正在写后半段，此时前半段已经完成，可以读取它来更新电池电压。
void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *hadc)  // ADC 半传输完成的 HAL 回调。
{
    if (hadc->Instance == ADC1)  // 只处理连接电池电压传感器的 ADC1。
    {
        Battery_Process_Samples(0);  // 前半段已经写完，从下标零开始计算平均值。
    }
}

// 循环 DMA 已填完后半段并准备回到起点，此时读取后半段更新电池电压。
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)  // ADC 整块传输完成的 HAL 回调。
{
    if (hadc->Instance == ADC1)  // 其他 ADC 外设的回调不进入电池采样处理。
    {
        Battery_Process_Samples(ADC_BUFFER_SIZE / 2);  // 从一半的位置读取刚被填满的后半段。
    }
}

// ADC1 采样异常时记录电池故障，供电联锁在控制任务中处理。
void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *hadc)  // ADC 驱动报告错误时调用。
{
    if (hadc->Instance == ADC1)  // 仅 ADC1 错误影响电池采样。
    {
        Battery.Stop();  // 锁存电池故障，后续由控制任务处理供电。
    }
}

/**
 * @brief GPIO中断回调函数
 *
 * @param GPIO_Pin 中断引脚
 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)  // HAL 的 GPIO 外部中断入口。
{
    // USER KEY 的按下事件由控制任务轮询并消抖，此回调预留给外部中断。
    (void)GPIO_Pin;  // 当前没有使用引脚编号，显式标记该参数未用。
    if (!init_finished)  // 初始化尚未结束时直接离开回调。
    {
        return;  // 跳过应用逻辑，本次外部中断不处理。
    }
}

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
