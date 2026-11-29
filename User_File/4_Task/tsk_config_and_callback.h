/**
 * @file tsk_config_and_callback.h
 * @author yssickjgd (1345578933@qq.com)
 * @brief 供 main.c 和 freertos.c 调用的应用初始化、三路任务循环以及 TIM5 回调入口。
 * @version 0.1
 * @date 2023-08-29 0.1 23赛季定稿
 * @date 2023-01-17 1.1 调试到机器人层
 *
 * @copyright USTC-RoboWalker (c) 2023-2024
 *
 */

#ifndef TSK_CONFIG_AND_CALLBACK_H  // 首次包含时才展开此文件，防止重复声明。
#define TSK_CONFIG_AND_CALLBACK_H  // 标记这个头文件已经展开。

#ifdef __cplusplus  // 仅在 C++ 编译时处理 C 链接声明边界。
extern "C" {  // 导出 C 链接名称，使 main.c 和 freertos.c 能调用这些入口。
#endif  // 结束本层条件编译。

/* Includes ------------------------------------------------------------------*/

/* Exported macros -----------------------------------------------------------*/

/* Exported types ------------------------------------------------------------*/

/* Exported variables --------------------------------------------------------*/

/* Exported function declarations --------------------------------------------*/

/**
 * @brief main() 在启动调度前调用一次，绑定设备、回调和电池采样。
 * 初始化后先等待有效电池采样，由控制任务决定何时开启供电和舵机 PWM。
 */
void Task_Init(void);  // 上电设备初始化入口，由 main.c 调用一次。

/**
 * @brief controlTask 的 1 ms 常驻循环。
 * 汇总反馈和视觉结果，运行状态机，下发电机与舵机指令，并发布灯色和遥测。
 */
void Task_Control_Run(void);  // 进入 1 ms 整车控制循环。

/**
 * @brief imuTask 的 1 ms 常驻循环。
 * 发布航向、航向角速度、时间和有效性，供 controlTask 判断静止、航向与反馈是否超时。
 */
void Task_Imu_Run(void);  // 进入 1 ms BMI088 采样与姿态发布循环。

/**
 * @brief statusTask 的 10 ms 常驻循环。
 * 刷新 WS2812，处理接收异常后的 DMA 恢复，每五轮尝试向 MaixCAM 发送一次遥测。
 */
void Task_Status_Run(void);  // 进入 10 ms 灯光与串口服务循环。

/** @brief HAL 定时器中断回调在 TIM5 到期时转发到此，延续时间戳计数。 */
void Task_Timestamp_Overflow(void);  // 转发 TIM5 计时周期，扩展系统时间戳。

#ifdef __cplusplus  // 仅在 C++ 编译时处理 C 链接声明边界。
};  // 结束 C 链接声明区。
#endif  // 结束本层条件编译。

#endif  // 结束本层条件编译。

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
