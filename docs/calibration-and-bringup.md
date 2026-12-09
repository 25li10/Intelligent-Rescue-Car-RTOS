# 硬件接线、台架上电标定与赛场 3 分钟调试指南

本指南面向实车装调与比赛现场操作，覆盖接线安全红线、首次上电自检、舵机与底盘参数标定、视觉几何/阈值调整，以及灯光/遥测故障码速查。

> 固件源码中的当前标定常量位于 [tsk_config_and_callback.cpp](../User_File/4_Task/tsk_config_and_callback.cpp#L49-L112) 与 [rescue_mission.h](../User_File/3_Robot/Mission/rescue_mission.h#L47-L82)；视觉端参数位于 [maixcam/config.json](../maixcam/config.json)。

---

## 1. 硬件接线与供电安全红线

### 1.1 供电隔离（上电前必核对）

- **唯一车载电源**：6S 锂电池接入 DM-MC02 总电源输入（`PC4 / ADC1_INP4` 监测整包电压，`< 19.8 V` 锁死停机并关断 `DC24_0/1`、`DC5` 及双舵机 PWM）。
- **舵机与相机供电**：电池有效且两路 PWM 均启动后，`PC15` 开启板载舵机排针 5 V；欠压、采样故障或 PWM 启动失败时保持断电。四排合计上限 `2 A`。双舵机峰值电流未确认前，先单只空载验证；若总负载超限，舵机正极改接容量足够的外部 BEC，并脱离板载 5 V。MaixCAM 由独立 BEC 供电，与主板共地，不并接正极。
- **USB-C 口防倒灌**：DM-MC02 的 USB-C 口含单向防倒灌二极管 `D14`，不会反向给 MaixCAM 供电；USB 直连方案下 MaixCAM 仍需由独立 5V BEC 供电。

### 1.2 关键引脚与外设连接表

| 模块 | DM-MC02 接口 / 引脚 | 对端连接 | 方向 / 参数备注 |
| --- | --- | --- | --- |
| 右履带电机 | `FDCAN1` | 右轮 `C610 + M2006`，拨码 `ID = 1`（`0x201`） | 车体前进方向为 **`-1`** |
| 左履带电机 | `FDCAN2` | 左轮 `C610 + M2006`，拨码 `ID = 2`（`0x202`） | 车体前进方向为 **`+1`** |
| 右侧倒 L 杆舵机 | `PE9`（`SERVO_1__PWM` / `TIM1_CH1`） | 第 2 排：`PE9 / 5V / GND` | `50 Hz`，软限位 `[900, 2100] us` |
| MaixCAM 俯仰舵机 | `PA0`（`SERVO_3__PWM` / `TIM2_CH1`） | 第 4 排：`PA0 / 5V / GND` | `50 Hz`，软限位 `[900, 2100] us` |
| 通信方式 A（优先） | `PA11 / PA12`（USB-C） | MaixCAM USB-C（切换为 **USB Host** 模式） | MaixCAM 识别 `/dev/ttyACM0` |
| 通信方式 B（备选） | `PA9 (TX)` / `PA10 (RX)` / `GND` | MaixCAM `A18 (UART1_RX)` / `A19 (UART1_TX)` / `GND` | `115200 8N1`，**严禁跨接 5V/3.3V 电源线** |
| 一键启动按键 | `PA15`（`KEY__INPUT`） | 板载 USER KEY | 低有效，25 ms 消抖，上电按住须先松开 |
| 状态灯 / 蜂鸣器 | `PA7`（WS2812 / `SPI6`）、`PB15`（`TIM12_CH2`） | 板载外设 | 灯色与鸣叫含义见第 5 节 |

---

## 2. 台架首次上电与基础验证 SOP（严禁跳过）

> 首次上电请先将小车履带**架空离地**，舵机摇臂先**拆离机械连杆**，避免未标定脉宽顶坏机构或飞车。

### 步骤 1：编译并烧录固件

```powershell
cmake -S . -B build/verify -G Ninja -DCMAKE_BUILD_TYPE=Debug "-DCMAKE_TOOLCHAIN_FILE=cmake/gcc-arm-none-eabi.cmake"
cmake --build build/verify --parallel 2
openocd -f openocd.cfg -c "program build/verify/dm02_test.elf.elf verify reset exit"
```

### 步骤 2：无载冷启动自检（不要按 `PA15`）

1. 接通 6S 电源，用万用表对照 MaixCAM HUD 显示的整包电压（`battery_mv / 1000.0`），确认与真实电压偏差在可接受范围。
2. 观察板载 WS2812：
   - 保持未选边状态时，应按电池电压显示 **绿 → 黄 → 红** 渐变（`>= 25.2 V` 纯绿，`<= 21.6 V` 纯红）。
   - 若持续纯红，检查电池电压是否 `< 19.8 V` 或 ADC 异常。
3. 静止放置约 1~2 秒等待 `BMI088` 静止校准完成；当电池、双轮 CAN 反馈、IMU、双舵机和串口健康全部就绪后，蜂鸣器会**短鸣 `100 ms` 一次**。
4. 示波器或逻辑分析仪测量 `PE9`、`PA0`：确认 PWM 周期为 **`20 ms (50 Hz)`**，冷启动等待电池采样期间保持无输出，电池就绪后平稳输出初始安全脉宽且无毛刺。
5. 核对双向串口链路：
   - 在 MaixCAM 触屏分别点击 `RED` / `BLUE`，确认 DM-MC02 板载 WS2812 立即同步切换为红/蓝队色，且顶部 HUD 末尾显示 `USB` 或 `UART`（无 `NO_LINK`）。
   - 拔掉通信线后，确认 HUD 故障位在 `300 ms` 内反映超时，MC02 停止驱动输出。

---

## 3. 执行机构与底盘标定

### 3.1 双舵机端点标定（`BENCH 1M` 模式）

1. 在 MaixCAM 触屏点击 `MODE` 切换至 `BENCH 1M`（`RESCUE_MODE_BENCH_STRAIGHT`），**不要按 `PA15`**。
2. 点击 `GATE` 与 `PITCH` 按钮，分别切换右侧倒 L 杆的 `OPEN / CLOSED` 与俯仰舵机的 `FAR / NEAR` 端点，观察舵机转向、行程与排针 5 V 压降。
3. 装上连杆后检查两端不会顶死。四个端点和慢速参数集中在 [tsk_config_and_callback.cpp](../User_File/4_Task/tsk_config_and_callback.cpp#L101-L106)，自动任务、MaixCAM 台架切换与遥控共用端点。

| 舵机位置 | 固件常量 | PWM | 角度与确认依据 |
|---|---|---|---|
| 杆平放、闭杆 | `Gate_Closed_Us` | `1500 µs` | 舵机轴标称 `150°`，实车确认平放 |
| 杆抬起、开杆（正式版上电位） | `Gate_Open_Us` | `1800 µs` | 舵机轴标称 `195°`，实车确认从平放抬起 `45°` |
| 相机直立、远视（正式版上电位） | `Pitch_Far_Us` | `1500 µs` | 相机舵机调零中位 `135°` |
| 相机低头、近视 | `Pitch_Near_Us` | `1050 µs` | 实车确认需向减小脉宽的方向转；`1050 µs` 保留原 `450 µs` 行程，终点和画面待上板确认 |

杆的标称轴角按 `500–2500 µs` 对应 `0–300°` 换算。相机若同样采用 `500–2500 µs` 线性对应 `0–270°`，近视轴角约 `74°`，相对远视转约 `61°`；这不是镜头对地的实测俯角。近视画面应覆盖车前围框口、扫杆区及前向紫坡。两路软件脉宽限位仍为 `[900, 2100] µs`。

两路运行时以 `500 µs/s` 逐步改变 PWM，杆换位约 `0.6 s`、相机约 `0.9 s`，之后仍需等待软件到位裕量。首次输出 PWM 时没有实际轴角反馈，断电后若位置被动改变，上电回到初始位的速度由舵机自身决定。

#### SBUS 手动调节

在触屏选择 `BENCH 1M` 并保持待机。车停稳后，右摇杆回中，将 CH5 从低档拨到中档使能。CH5 低档停车，高档停稳后交还任务控制。失联后控制器会停车，重连后需低档重新使能。CH5 交还任务后，`PA15` 仍启动一米直行。

| 通道 | 实测行程 | 作用 |
|---|---|---|
| CH1 / CH2 | 600–1400，中心 1000 | 右摇杆转向 / 前后。角速度上限 `0.60 rad/s`，线速度指令上限 `0.15 m/s`，按当前轮径和 50 rpm 限制，纯直行约 `0.137 m/s` 饱和 |
| CH3 | 200–1800 | 相机从远视 `1500 µs` 连续调到近视 `1050 µs`，中位 `1275 µs` |
| CH5 | 200 / 1000 / 1800 | 停车 / 手动 / 任务 |
| CH6 | 200 / 1000 / 1800 | 倒 L 杆闭 / 半开 / 开，对应 `1500 / 1650 / 1800 us` |

进入手动时，舵机会缓动至 CH3 和 CH6 的当前位置对应目标。退出手动时，两路舵机恢复任务目标。

### 3.2 履带里程系数与等效轮距标定

1. **里程标定**：在平地进入 `BENCH 1M` 模式，按一次 `PA15` 执行 1.00 m 定距直行（再次按 `PA15` 可随时柔和减速停车）。用卷尺测实际行进距离 $d_{\text{real}}$，按比例更新 [tsk_config_and_callback.cpp](../User_File/4_Task/tsk_config_and_callback.cpp#L64-L66)：
   - `Drive_Wheel_Diameter_Mm`（当前 `58.0f`）
   - `Drive_Odometry_Scale`（当前 `0.90f`，新值 $\approx \text{旧值} \times \frac{1.00}{d_{\text{real}}}$）
2. **等效轮距与 LADRC 增益**：
   - `Drive_Effective_Track_Width_M`（当前 `0.22f`）：若原地差速转向角速度偏慢/偏快或履带滑移明显，可按实测微调；定角转向由 `BMI088` 航向闭环主导，轮距主要影响前馈与曲率混控。
   - 左右轮 `b0` 模型增益（默认均为 `40.0f`）可在 [tsk_config_and_callback.cpp](../User_File/4_Task/tsk_config_and_callback.cpp#L82-L94) 分别微调。
3. **赛场关键距离参数**（位于 [rescue_mission.h](../User_File/3_Robot/Mission/rescue_mission.h#L61-L82)）：
   - `bump_cross_distance_m`（`0.55 m`）：越过出发区前 3 根 `300×60×10 mm` 减速带距离。
   - `target_capture_dist_mm`（`210 mm`）与 `home_drop_dist_mm`（`230 mm`）：远视切近视触发距离（须大于 `config.json` 中 `min_reachable_far_distance_mm()`，否则 `cfg.validate()` 会拒绝启动）。
   - `drop_push_distance_m`（`0.16 m`）与 `drop_backout_distance_m`（`-0.24 m`）：越过 `20 mm` 紫色三角斜坡推距与倒车复核距离。

---

## 4. 赛场 3 分钟调试标定清单

进入正式比赛场地后的 3 分钟调试窗口内，按以下优先级核对 [maixcam/config.json](../maixcam/config.json)：

1. **确认视觉模式与模型加载**：
   - 启动程序后观察触屏顶部状态栏，确认显示 `HYB <fps>fps USB`（或 `UART`）；若出现琥珀色 `LAB(FB)`，说明 `yolo_model_path` 缺失或加载失败，需核对 `/root/models/` 下 `.mud`/`.cvimodel` 路径或切至 `VIS:LAB` 并完成下方 LAB 核对。
2. **核对红/蓝安全区左右半区分布**：
   - 从场地中央正对本方安全区观察：若“物资半区”在中间 `20 mm` 黑色分隔条**左侧**、“伤员半区”在**右侧**，则保持 `material_half_on_left_red = true` / `material_half_on_left_blue = true`；若镜像相反则改为 `false`。
3. **核对近视 ROI 像素框（低头 NEAR 档）**：
   - 切至 `BENCH 1M` 并点击 `PITCH` 低头，通过屏幕叠画的 ROI 框肉眼对齐：
     - `near_corral_roi`（默认 `[88, 128, 144, 96]`）：覆盖前推板 + 左挡杆 + 右倒 L 杆合围后的围框内腔。
     - `near_sweep_roi`（默认 `[232, 118, 64, 106]`）：覆盖右倒 L 杆放下时的扫掠路径，确保有异物/浅蓝块时禁止关杆。
     - `near_drop_roi`（默认 `[40, 20, 240, 108]`）与 `near_ramp_band_y`（默认 `[95, 145]`）：覆盖车前紫坡内沿及卸货确认视野。
4. **现场光照 LAB 阈值快速校准**：
   - `hybrid` 模式下重点核对 `red_zone`、`blue_zone`、`purple_ramp`、`cyan` 与 `arena_floor_lab`；若开启 6 类 YOLO（`yolo_use_lab_surfaces: false`），也需确保 `black`（用于 20 mm 黑色中线回退定位）与 `purple_ramp`（用于前缘紫坡条提取）在现场光下有效。
   - 若现场反光导致近视 LAB 未知障碍误报偏多，可通过触屏切至 `VIS:YOLO` 临时关闭近视 LAB 兜底；若模型表现异常，一键切至 `VIS:LAB` 回退纯 LAB。
5. **发车前最终检查（切回 `MATCH` 模式）**：
   - 触屏选中本轮抽签队色（`RED` / `BLUE`）与出发区（`Z1`~`Z4`）。
   - 首轮求稳建议保持 `LOAD:1`（`max_materials_per_trip = 1`），首单与混运稳定后再开 `2` 或 `3`。
   - 确认 DM-MC02 板载 WS2812 **常亮**（非闪烁）本方队色，HUD 无故障码且显示 `SETUP`。
   - 裁判发令后，**仅按一次 `PA15 USER KEY`** 启动比赛，随后切勿再触碰车体或屏幕。

---

## 5. 指示灯、蜂鸣器与故障码速查

### 5.1 板载 WS2812（`PA7`）状态表

| 灯光表现 | 含义 | 处理建议 |
| --- | --- | --- |
| **恒亮纯红** | 电池欠压/采样故障（最高优先级）或 `MISSION_FAULT_STOP` | 查 HUD `battery_mv` 与 `F:0x..` 故障码；低压锁死须更换/充电并断电重启 |
| **琥珀黄** | `MISSION_ESCAPE_RECOVERY`（堵转或打滑脱困中） | 正常脱困态；连续 3 次或累计 10 s 无进展会转红锁停 |
| **常亮红 / 蓝** | 已选定红方/蓝方，且全部发车硬件条件就绪 | 可按 `PA15` 发车 |
| **闪烁红 / 蓝**（250 ms） | 已选队色，但硬件或视觉串口尚未全部就绪 | 核对蜂鸣器是否已就绪鸣叫、电机/IMU/视觉链路是否在线 |
| **绿 ↔ 黄 ↔ 红渐变** | 未选边（`TEAM_UNSET`），按 6S 平均单节电压（`4.2 V → 3.6 V`）指示电量 | 在 MaixCAM 触屏点选 `RED` 或 `BLUE` |

### 5.2 蜂鸣器（`PB15`）提示音

- **短鸣一次（`100 ms`）**：上电后全部底盘/电源/IMU/CAN/舵机/串口条件首次满足，进入可发车状态。
- **较长提示音（`220 ms`）**：按下 `PA15` 但发车被拒绝（`launch_rejected_cue`）——常见原因：未选红/蓝方、视觉帧不新鲜/未完成赛前到位排空、或某项硬件/舵机未就绪。

### 5.3 MaixCAM HUD 故障码 `F:0x..` 排查表

HUD 第二行末尾以十六进制按位或显示 `fault_flags`（例如 `F:0x10` 表示仅视觉超时，`F:0x12` 表示电机超时 + 视觉超时）：

| 位值 | 标志名 | 常见原因与排查 |
| --- | --- | --- |
| `0x01` | `BATTERY` | 6S 低于 `19.8 V`、未接动力电池或 ADC1 采样超时/饱和 |
| `0x02` | `MOTOR_TIMEOUT` | 任一 C610 未上电、CAN 线松动或拨码非 `ID1 (CAN1)` / `ID2 (CAN2)` |
| `0x04` | `IMU_TIMEOUT` | BMI088 仍在初始化或 SPI2 采样超时（失败每 3 s 自动重试） |
| `0x08` | `CAN_TX` | CAN 总线未接终端/断线导致发送挂起或 Bus-Off |
| `0x10` | `VISION_TIMEOUT` | 超过 `300 ms` 未收到有效 `MSG_VISION_STATE`（检查线缆、串口模式或视角排空） |
| `0x20` | `SERVO` | `TIM1`/`TIM2` PWM 启动失败或由电池故障联动锁停 |
| `0x40` | `UART_RX` | 活跃视觉串口出现 RX 错误、溢出、USB 断连或 `USART1` DMA 恢复锁存 |
