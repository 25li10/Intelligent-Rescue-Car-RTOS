# MaixCAM ↔ DM-MC02 二进制通信协议 v1 与双串口规范

本文档定义上位机（MaixCAM 触屏版 Python：`maixcam/protocol.py`、`maixcam/serial_link.py`）与下位机（DM-MC02 STM32H723 C++：`User_File/1_Middleware/Protocol/rescue_protocol.h/.cpp`、`User_File/4_Task/tsk_config_and_callback.cpp`）之间的完整通信协议、字节布局、双传输链路切换与安全握手机制。

---

## 1. 传输层：USB-C CDC 与硬件 UART1 双通道并存

系统同时保留两套物理通道，实车二选一接入即可，两端默认自动适配：

| 通道 | MaixCAM 端 | DM-MC02 端 | 说明 |
| --- | --- | --- | --- |
| **USB-C CDC**（优先） | USB Host 模式 `/dev/ttyACM*`（`_PosixRawSerial` 8N1 非阻塞） | `PA11/PA12`（`USB_OTG_HS` Full-Speed CDC） | `D14` 防倒灌二极管不向 MaixCAM 供电；插拔或重枚举会递增 `USB_Get_Rx_Epoch()` |
| **硬件 UART1** | `/dev/ttyS1`（`A19 TX`, `A18 RX`, `115200 8N1`） | `USART1`（`PA9 TX`, `PA10 RX`，DMA1 Stream5 RX / Stream6 TX） | 仅接 TX/RX/GND，**不跨接电源**；DMA 错误在 `statusTask` 中非阻塞隔离恢复 |

### 1.1 双通道隔离与切换规则

- **DM-MC02 侧**：
  - `USART1` 与 `USB CDC` 各自拥有独立的 `256 B` 单生产者/单消费者无锁环缓冲与独立的 `Class_Rescue_Protocol_Parser`，未接线口不会干扰当前活跃链路。
  - 首个解码出有效协议帧的通道锁定为 `Active_Vision_Transport`。若当前活跃链路静默超过 `Vision_Transport_Switch_Idle_Ms`（**`200 ms`**），另一健康通道收到有效帧时允许平滑接管。
  - **20 Hz 遥测广播**：`statusTask` 每 `50 ms`（20 Hz）将同一帧 `MSG_TELEMETRY` 同时尝试通过 `USART1` 与 `USB CDC` 发送（各自就绪才发），仅在当前活跃链路上确认瞬态诊断标志（`FAULT_FLAG_UART_RX` / `FAULT_FLAG_CAN_TX`）的已发送序列号。
  - **断线/溢出保护**：活跃通道若发生 DMA/USB 异常、重枚举纪元（`epoch`）跳变或环缓冲溢出，立即丢弃未消费字节、重置解析器、通知状态机失效旧视觉观测并在必要时置位 `FAULT_FLAG_UART_RX`。
- **MaixCAM 侧（`DualSerialTransport`）**：
  - `maixcam/config.json` 中 `serial_mode` 支持 `"auto"`（默认）、`"usb"`、`"uart"`。
  - `"auto"` 模式下每 `0.5 s` 扫描 `/dev/ttyACM*`；优先打开 USB CDC，拔线/IO 错误时自动切换回 `/dev/ttyS1`；当 UART 处于空闲无有效遥测超过 `0.6 s` 且检测到新接入的 USB CDC 设备时自动切回 USB。
  - 每次链路切换递增 `generation` 并重置 `RescueProtocolParser` 防止残留半帧污染。

---

## 2. 帧格式与校验

所有多字节整数字段均采用 **小端序（Little-Endian）**，协议层不包含浮点数，避免跨平台浮点编码差异。

```text
Offset  0      1      2       3         4      5              6 .. 6+len-1     6+len .. 7+len
      +------+------+-------+---------+------+--------------+----------------+---------------+
      | 0xAA | 0x55 |  ver  |  type   | seq  | payload_len  |  payload[...]  |   crc16 (LE)  |
      | 1 B  | 1 B  |  1 B  |   1 B   | 1 B  |     1 B      |    0..64 B     |      2 B      |
      +------+------+-------+---------+------+--------------+----------------+---------------+
```

- **帧头**：`SOF0 = 0xAA`，`SOF1 = 0x55`。
- **协议版本**：`ver = 0x01`。
- **有效载荷上限**：`payload_len <= 64`，单帧最大总长度 `72 B`（`6 + 64 + 2`）。
- **CRC16-CCITT**：多项式 `0x1021`，初值 `0xFFFF`，输入输出无反射，无终异或；校验范围覆盖 `ver`、`type`、`seq`、`payload_len` 与全部 `payload` 字节（不含 `0xAA 0x55`）。
- **流式重同步**：当版本号非法、长度越界或 CRC 校验失败时，解析器将缓冲左移至下一个潜在的 `0xAA 0x55` 同步头继续解析；C++ 侧提供 `Poll_Buffered_Frame()` 在重同步后无需等待新字节即可连续排出已缓冲完整帧。

---

## 3. 消息类型总览

| `msg_type` | 名称 | 方向 | 载荷长度 | 推荐周期 / 触发条件 |
| --- | --- | --- | --- | --- |
| `0x01` | `MSG_HEARTBEAT` | MaixCAM → MC02 | `8 B` | `5 Hz`（每 `200 ms`） |
| `0x02` | `MSG_SET_CONFIG` | MaixCAM → MC02 | `4 B` | 赛前配置变化时立即发 + 每 `250 ms` 保底重发（发车锁定后停止） |
| `0x03` | `MSG_VISION_STATE` | MaixCAM → MC02 | `20 B` | `20 Hz`（每 `50 ms`） |
| `0x04` | `MSG_BENCH_ACTUATOR` | MaixCAM → MC02 | `4 B` | 仅 `PRE_MATCH` 且 `BENCH_STRAIGHT` 模式下触屏点击 `GATE`/`PITCH` 触发 |
| `0x81` | `MSG_TELEMETRY` | MC02 → MaixCAM | `28 B` | `20 Hz`（每 `50 ms`，`statusTask` 静态缓冲发送） |

---

## 4. 各消息载荷字节布局

### 4.1 `0x01 MSG_HEARTBEAT`（8 B，`<IBBH`）

| 偏移 | 类型 | 字段 | 说明 |
| --- | --- | --- | --- |
| `0..3` | `uint32` | `vision_uptime_ms` | MaixCAM 进程单调运行毫秒数；用于检测相机端重启 |
| `4` | `uint8` | `camera_ok` | `1` 表示相机正常采集，`0` 异常 |
| `5` | `uint8` | `ui_state` | `0 = SETUP`，`1 = LOCKED` |
| `6..7` | `uint16` | `reserved` | 保留，填 `0` |

> **硬约束**：心跳仅维护 `TEL_FLAG_LINK_ALIVE`（超时 `1000 ms`），**绝不刷新视觉新鲜度时间戳，绝不续期任何底盘运动**。若 `vision_uptime_ms` 发生非正常 32 位回绕的倒退，STM32 立即作废当前视觉会话，等待下一帧有效视觉建立新会话基准。

### 4.2 `0x02 MSG_SET_CONFIG`（4 B，`<BBBB`）

| 偏移 | 类型 | 字段 | 取值说明 |
| --- | --- | --- | --- |
| `0` | `uint8` | `team` | `0 = UNSET`，`1 = RED`，`2 = BLUE` |
| `1` | `uint8` | `start_zone` | `1..4`（抽签出发区；`0` 表示未设） |
| `2` | `uint8` | `run_mode` | `0 = COMPETITION`（正式比赛），`1 = BENCH_STRAIGHT`（台架 1 m 直行与舵机标定） |
| `3` | `uint8` | `max_materials_per_trip` | `1..3`（首单解锁后每趟物资混运上限，固件端强夹紧至 `[1, 3]`） |

> 仅在 `MISSION_PRE_MATCH` 且未发车锁定时生效。退出 `BENCH_STRAIGHT` 切回比赛模式或清除台架舵机覆写时，STM32 自动命令开杆 + 抬头远视，并设置赛前 RX 栅栏要求到位后的全新远视帧才允许发车。

### 4.3 `0x03 MSG_VISION_STATE`（20 B，`<HBBHhHhHBBBBBB`）

| 偏移 | 类型 | 字段 | 说明 |
| --- | --- | --- | --- |
| `0..1` | `uint16` | `frame_seq` | 相机单调递增帧号（支持 16 位正常回绕） |
| `2` | `uint8` | `camera_view` | `0 = TRANSITION`（切换中），`1 = FAR`（抬头远视），`2 = NEAR`（低头近视） |
| `3` | `uint8` | `target_type` | `0 = NONE`，`1 = GREEN`，`2 = BLACK`，`3 = ORANGE`，`4 = CYAN` |
| `4..5` | `uint16` | `flags` | 视觉状态位掩码（见第 5.1 节 `VIS_FLAG_*`） |
| `6..7` | `int16` | `target_err_x_mrad` | 选中目标相对图像中心水平角误差（mrad，**目标偏左为正**，与车体 `+omega` 左转一致） |
| `8..9` | `uint16` | `target_dist_mm` | 选中目标估算地面距离（mm） |
| `10..11` | `int16` | `home_err_x_mrad` | 本方目标半区相对图像中心水平角误差（mrad，偏左为正） |
| `12..13` | `uint16` | `home_dist_mm` | 本方安全区估算地面距离（mm） |
| `14` | `uint8` | `corral_green_cnt` | 近视围框内绿色普通物资数量 |
| `15` | `uint8` | `corral_black_cnt` | 近视围框内黑色核心物资数量 |
| `16` | `uint8` | `corral_orange_cnt` | 近视围框内橘色伤员数量 |
| `17` | `uint8` | `corral_cyan_cnt` | 近视围框内浅蓝危险目标数量 |
| `18` | `uint8` | `corral_unknown_cnt` | 近视围框/扫掠区未知前景障碍数量 |
| `19` | `uint8` | `confidence` | 本帧综合置信度（`0..100`） |

### 4.4 `0x04 MSG_BENCH_ACTUATOR`（4 B，`<BBH`）

| 偏移 | 类型 | 字段 | 取值说明 |
| --- | --- | --- | --- |
| `0` | `uint8` | `gate_cmd` | `0 = KEEP`，`1 = POS_A (OPEN 抬起)`，`2 = POS_B (CLOSED 放下)` |
| `1` | `uint8` | `pitch_cmd` | `0 = KEEP`，`1 = POS_A (FAR 抬头)`，`2 = POS_B (NEAR 低头)` |
| `2..3` | `uint16` | `reserved` | 保留，填 `0` |

> 仅在 `MISSION_PRE_MATCH` 且 `run_mode == RESCUE_MODE_BENCH_STRAIGHT` 时接收；正式比赛模式下会被直接忽略。

### 4.5 `0x81 MSG_TELEMETRY`（28 B，`<IIBBBBHHHhhhBBBB`）

| 偏移 | 类型 | 字段 | 说明 |
| --- | --- | --- | --- |
| `0..3` | `uint32` | `uptime_ms` | STM32 `HAL_GetTick()` 运行毫秒数 |
| `4..7` | `uint32` | `match_elapsed_ms` | 本轮比赛已运行毫秒数（上限 `180000 ms`） |
| `8` | `uint8` | `mission_state` | 当前任务状态机枚举（见第 5.4 节） |
| `9` | `uint8` | `team` | MC02 已确认队色（`0/1/2`） |
| `10` | `uint8` | `start_zone` | MC02 已确认出发区（`0..4`） |
| `11` | `uint8` | `run_mode` | MC02 已确认运行模式（`0/1`） |
| `12..13` | `uint16` | `status_flags` | 下位机状态位掩码（见第 5.2 节 `TEL_FLAG_*`） |
| `14..15` | `uint16` | `fault_flags` | 下位机故障位掩码（见第 5.3 节 `FAULT_FLAG_*`） |
| `16..17` | `uint16` | `battery_mv` | 6S 电池整包电压（mV，例如 `24200` 表示 `24.2 V`） |
| `18..19` | `int16` | `yaw_cdeg` | 相对航向角，单位 `0.01 deg`，归一化至 `[-18000, 18000]` |
| `20..21` | `int16` | `vx_mm_s` | 估算线速度（mm/s，夹紧 `[-32000, 32000]`） |
| `22..23` | `int16` | `omega_mrad_s` | 估算角速度（mrad/s，夹紧 `[-32000, 32000]`） |
| `24` | `uint8` | `delivered_green` | 已确认交付的绿色物资数 |
| `25` | `uint8` | `delivered_black` | 已确认交付的黑色物资数 |
| `26` | `uint8` | `delivered_orange` | 已确认交付的橘色伤员数 |
| `27` | `uint8` | `max_materials_per_trip` | 当前生效的每趟物资上限（`1..3`） |

---

## 5. 位掩码与枚举定义

### 5.1 视觉标志位 `VIS_FLAG_*`（`MSG_VISION_STATE.flags`）

| Bit | 常量名 | 含义 |
| --- | --- | --- |
| `0` | `VIS_FLAG_TARGET_VALID` | 远视选中了符合当前策略的合法目标 |
| `1` | `VIS_FLAG_HOME_VALID` | 检测到本方安全区 |
| `2` | `VIS_FLAG_HOME_HALF_MATCH` | 当前朝向/围框中心已对准本趟货型对应的安全区半区（物资半区或伤员半区） |
| `3` | `VIS_FLAG_RAMP_VISIBLE` | 可见与本方安全区关联的紫色三角斜坡 |
| `4` | `VIS_FLAG_CORRAL_SAFE` | 近视围框内无浅蓝危险块且无未知前景障碍 |
| `5` | `VIS_FLAG_SWEEP_CLEAR` | 右侧倒 L 杆扫掠区（`near_sweep_roi`）清空，无危险块/未知物/压线物块 |
| `6` | `VIS_FLAG_DROP_CONFIRMED` | 卸货倒车后确认本趟预期货块已完整越过紫坡内沿进入目标半区且未误入错半区 |
| `7` | `VIS_FLAG_OPPONENT_NEAR` | 对手临近，或远视车道被未解释的前景占用。两者共用原有停止前进联锁，不要求模型具有对手类别。 |
| `8` | `VIS_FLAG_OPPONENT_ZONE_NEAR` | 检测到对方安全区临近（底部超过 `opponent_zone_near_y`） |
| `9` | `VIS_FLAG_REAR_CLEAR` | 显式后向传感器清空许可（当前仅前视单摄固定填 `0`，后退改由实测已扫前向走廊授权） |
| `10` | `VIS_FLAG_MOTION_STALLED` | 16×12 去均值空间运动估计器判定底盘有速度指令但画面停滞打滑 |
| `11` | `VIS_FLAG_DROP_PATH_CLEAR` | 卸货推进路径（本方区、关联紫坡、卸货区及前向推进走廊）连续无浅蓝危险块与未知前景 |
| `12` | `VIS_FLAG_GATE_OPEN_SETTLED_ACK` | MaixCAM 已收到开杆到位遥测、排空旧图像缓冲且 `VIS_FLAG_DROP_BASELINE_READY` 为真 |
| `13` | `VIS_FLAG_DROP_BASELINE_READY` | 卸货前基线已清洁锁定：未处于显式推进态、紫坡/中线无压线物块、当前框内货型与基线一致且路径安全 |
| `14..15` | `VIS_FLAG_SETTLE_GEN` (`3 << 14`) | 2 位非零到位代号回传（`1..3`，`0` 表示无回执）：远视下对应 `PRE_MATCH`，近视下对应 `GATE_CLOSE` / `GATE_OPEN` |

### 5.2 遥测状态位 `TEL_FLAG_*`（`MSG_TELEMETRY.status_flags`）

| Bit | 常量名 | 含义 |
| --- | --- | --- |
| `0` | `TEL_FLAG_CONFIG_LOCKED` | 一键发车后配置已锁定（触屏按钮自动禁用） |
| `1` | `TEL_FLAG_BATTERY_OK` | 6S 电池采样有效且未欠压锁死 |
| `2` | `TEL_FLAG_IMU_OK` | BMI088 姿态数据新鲜（`< 30 ms`） |
| `3` | `TEL_FLAG_MOTORS_OK` | 左右 M2006 CAN 反馈新鲜（`< 100 ms`） |
| `4` | `TEL_FLAG_VISION_FRESH` | 视觉帧新鲜（`< 300 ms`）且活跃串口接收链路健康 |
| `5` | `TEL_FLAG_FIRST_GREEN_UNLOCKED` | 首单单绿已完整入区解锁 |
| `6` | `TEL_FLAG_GATE_CLOSED` | 右侧倒 L 杆当前目标为关闭（放下） |
| `7` | `TEL_FLAG_GATE_SETTLED` | 右侧倒 L 杆已完成缓动插补并度过开环稳定裕量 |
| `8` | `TEL_FLAG_CAMERA_NEAR` | 俯仰舵机当前目标为低头近视（NEAR） |
| `9` | `TEL_FLAG_CAMERA_SETTLED` | 俯仰舵机已完成缓动插补并度过开环稳定裕量 |
| `10` | `TEL_FLAG_STALLED` | 底盘机械堵转检测触发 |
| `11` | `TEL_FLAG_LINK_ALIVE` | 心跳链路存活（`< 1000 ms`） |
| `12` | `TEL_FLAG_CARRYING_CASUALTY` | 当前本趟锁定的货物为橘色伤员（决定对准伤员半区） |
| `13` | `TEL_FLAG_DROP_PUSHING` | 显式处于卸货推坡阶段（供视觉冻结本趟卸货基线，不误清路径标志） |
| `14..15` | `TEL_FLAG_SETTLE_GEN` (`3 << 14`) | MC02 下发的 2 位非零到位代号（`1..3`），仅在相关舵机到位且处于对应状态时非零 |

### 5.3 故障标志位 `FAULT_FLAG_*`（`MSG_TELEMETRY.fault_flags`）

| Bit | 十六进制值 | 常量名 | 触发条件 |
| --- | --- | --- | --- |
| `0` | `0x01` | `FAULT_FLAG_BATTERY` | 未收到首帧有效 ADC 采样、ADC 饱和/超时（`>= 100 ms`）或 6S 低于 `19.8 V` 锁死 |
| `1` | `0x02` | `FAULT_FLAG_MOTOR_TIMEOUT` | 任一 M2006 反馈缺失或超过 `100 ms` 未更新 |
| `2` | `0x04` | `FAULT_FLAG_IMU_TIMEOUT` | BMI088 未就绪或姿态超过 `30 ms` 未更新 |
| `3` | `0x08` | `FAULT_FLAG_CAN_TX` | FDCAN 发送缓冲积压、发送失败或硬件/中断检测到 Bus-Off（瞬态事件保持至遥测确认发出） |
| `4` | `0x10` | `FAULT_FLAG_VISION_TIMEOUT` | 有效视觉帧超过 `300 ms` 未更新 |
| `5` | `0x20` | `FAULT_FLAG_SERVO` | 双舵机 PWM 初始化/启动失败，或因电池故障进入永久舵机锁停 |
| `6` | `0x40` | `FAULT_FLAG_UART_RX` | 活跃视觉串口 RX 异常、溢出或 `USART1` DMA 恢复失败锁存（瞬态事件保持至遥测确认发出） |

### 5.4 任务状态机枚举 `Enum_Mission_State`

| 值 | C++ 枚举名 | MaixCAM HUD 缩写 | 说明 |
| --- | --- | --- | --- |
| `0` | `MISSION_PRE_MATCH` | `PRE_MATCH` | 赛前配置待命，等待一键发车 |
| `1` | `MISSION_BENCH_STRAIGHT` | `BENCH_1M` | 台架 1 m 定距直行测试模式 |
| `2` | `MISSION_LAUNCH_CROSS_BUMPS` | `CROSS_BUMPS` | 发车后抬杆抬头定距航向保持越过 3 根减速带 |
| `3` | `MISSION_SEARCH_TARGET` | `SEARCH` | 远视慢速原地扫描寻找合法目标 |
| `4` | `MISSION_APPROACH_TARGET` | `APPROACH` | 远视低速视觉伺服逼近目标 |
| `5` | `MISSION_INSPECT_CORRAL` | `INSPECT` | 停车低头近视，连续多帧核验框内计数与扫掠区 |
| `6` | `MISSION_BACK_OUT_SEPARATE` | `SEPARATE` | 检测到危险块/未知物/超量/混装，抬杆后退并偏角重进 |
| `7` | `MISSION_CLOSE_GATE_VERIFY` | `CLOSE_VER` | 放下右倒 L 杆到位后近视复核，锁定本趟货型 |
| `8` | `MISSION_FIND_HOME` | `FIND_HOME` | 切抬头远视扫描寻找本方安全区 |
| `9` | `MISSION_APPROACH_HOME` | `GO_HOME` | 对准本趟货型对应的安全区半区逼近紫坡 |
| `10` | `MISSION_DROP_OPEN_AND_PUSH` | `DROP_PUSH` | 停车近视核验基线 → 抬右杆等到位回执 → 慢速顶过紫坡 |
| `11` | `MISSION_DROP_BACKOUT_VERIFY` | `DROP_VER` | 直线倒车退出 → 近视连续确认物块完整入区 |
| `12` | `MISSION_ESCAPE_RECOVERY` | `ESCAPE` | 堵转或视觉打滑后的有界倒退与交替 45° 脱困 |
| `13` | `MISSION_MATCH_FINISHED` | `FINISHED` | 运行满 `180 s` 自动停机完赛 |
| `14` | `MISSION_FAULT_STOP` | `FAULT` | 严重硬件故障、持续视觉中断（`4 s`）或连续无进展（`10 s` / 连续 3 次脱困）锁停 |

---

## 6. 关键安全握手机制

1. **视觉会话重启重同步**：
   - 正常接收要求 `frame_seq` 向前推进（支持 16 位正常回绕）；重复帧与单次乱序旧帧会被丢弃。
   - 若心跳无重启信号但视觉静默 `>= 150 ms` 后 `frame_seq` 倒退至 `0..5`（步长 `> 4`），或静默 `>= 1000 ms` 后倒退至 `0..32`，需连续 3 帧按节奏（间隔 `>= 20 ms`、每步 `<= 4`）递增的观测才会确认相机重启并建立新会话。
2. **2 位到位代号（`SETTLE_GEN`）与相机队列排空**：
   - Sipeed MaixCAM MMF 的 `Camera.clear_buff()` 在部分固件上为空操作，因此 `maixcam/main.py` 在每次观察到视角切换、舵机到位或新 `TEL_FLAG_SETTLE_GEN`（`1..3` 循环）时，主动通过真实 `cam.read()` 排空 `buff_num + 1` 帧（开启 `yolo_dual_buff=True` 时再 `+1` 帧覆盖 NPU 双缓冲管线延迟）。
   - 排空完成前，MaixCAM 主动扣留 `camera_settled` / `gate_settled` / `VIS_FLAG_SETTLE_GEN` 与 `VIS_FLAG_GATE_OPEN_SETTLED_ACK`，防止切换前的陈旧画面误授权发车、关杆确认或开杆推坡。
3. **倒车停稳硬件边界联锁**：
   - 任一主动倒车中止或正常结束后，DM-MC02 必须等待左右两路 FDCAN 的零扭矩帧实际完成硬件发送（`TXBTO == 1`、`TXBRP == 0`、`TXBCF == 0`）且硬件 `RX FIFO0` 为空后，才锁存停稳边界，并要求左右电机此后各自上报新的静止 CAN 反馈帧后才放行后续转向动作。
