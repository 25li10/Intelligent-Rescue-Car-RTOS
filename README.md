# Intelligent-Rescue-Car（智能救援小车）

本仓库为 **智能+工程创新赛道 — 智能救援赛项** 的整车嵌入式固件与上位机视觉工程，采用 **DM-MC02（STM32H723VGTx + FreeRTOS）** 作为实时运动控制与安全联锁主控，搭配 **MaixCAM 触屏版（SG2002 / MaixPy v4）** 完成单轴俯仰双视角混合视觉识别（YOLO11n/YOLOv8 NPU + 轻量 LAB）与赛前触屏选边配置。

> 工程目录名为 `Intelligent-Rescue-Car-rtos`，固件 CMake 目标与 `.ioc` 文件名仍保留 `dm02_test`（不顺带改名）。协作者与智能体开始任务前请先阅读 [AGENTS.md](AGENTS.md) 与 [CONTRIBUTING.md](CONTRIBUTING.md)。

## 系统概览

| 子系统 | 硬件配置 | 固件 / 软件实现 |
| --- | --- | --- |
| 主控板 | 达妙 DM-MC02（`STM32H723VGTx`） | STM32CubeMX + CMSIS-RTOS2 / FreeRTOS 10.3.1（`controlTask` 1 ms / `imuTask` 1 ms / `statusTask` 10 ms） |
| 履带底盘 | 双 `M2006 + C610`（右 `FDCAN1 / 0x201` 方向 `-1`，左 `FDCAN2 / 0x202` 方向 `+1`） | 每轮独立 LADRC 速度环 + `(v, ω)` 差速运动学 + 定距/定角/堵转检测（`Class_Chassis_Drive` / `Class_Straight_Drive`） |
| 姿态传感器 | 板载 `BMI088`（`SPI2`） | 1 kHz 采样 + EKF 姿态与相对航向解算（`imuTask`） |
| 执行机构 | 2 路 50 Hz 三线 PWM 舵机：`PE9`（右侧倒 L 型合规围框杆）、`PA0`（MaixCAM 单轴俯仰） | 运行时预装 `50 Hz` PWM、软限位 `[900, 2100] us`、缓动限速与到位计时（`Class_PWM_Servo`） |
| 视觉与交互 | MaixCAM 触屏版（SG2002） | 抬头远视（FAR）+ 低头近视（NEAR）双视角接力；支持 `hybrid`（YOLO + LAB）/ `yolo` / `lab` 三模式与赛前触屏选边 |
| 上下位机通信 | 双串口并存：`USB-C CDC`（`/dev/ttyACM*`）与 `USART1`（`PA9/PA10` ↔ MaixCAM `A18/A19`） | 二进制协议 v1（CRC16-CCITT），独立环缓冲/解析器与自动热切故障转移，双路同步输出 20 Hz 遥测 |
| 电源与状态 | `6S` 电池监测（`PC4 / ADC1`）、`PA15` 一键发车、`PA7` WS2812、`PB15` 蜂鸣器 | 低于 `19.8 V` 锁死停机并断电轨/舵机；外接独立 `5V BEC` 为舵机与 MaixCAM 供电（默认关闭板载 `DC5`） |

## 仓库目录结构

```text
Intelligent-Rescue-Car-rtos/
├── Core/                     # STM32CubeMX 生成的启动、外设与 FreeRTOS 入口（USER CODE 维护）
├── Drivers/                  # STM32H7 HAL 与 CMSIS 驱动
├── Middlewares/              # FreeRTOS、USB CDC 中间件及 CMSIS-DSP 静态库
├── USB_DEVICE/               # STM32 USB OTG HS Full-Speed CDC 设备栈
├── User_File/                # 固件核心业务（四层结构）
│   ├── 1_Middleware/         #   Driver (ADC/CAN/SPI/UART/USB/WDG)、Algorithm、Protocol (rescue_protocol)、Timestamp
│   ├── 2_Device/             #   Battery、IMU (BMI088)、Motor (DJI/DM)、Servo、Plotter、BSP (Buzzer/Key/Power/WS2812)
│   ├── 3_Robot/              #   Drive (straight_drive / chassis_drive)、Mission (rescue_mission 状态机)
│   └── 4_Task/               #   FreeRTOS 任务入口与硬件联锁调度 (tsk_config_and_callback.cpp)
├── maixcam/                  # MaixCAM 触屏视觉、双串口传输、YOLO/LAB 混合检测、采图工具与 App 打包配置
├── tests/                    # Python 单元测试（策略/协议/视觉/YOLO/串口）与 C++ 固件宿主模拟测试
├── scripts/                  # 仓库策略检查、智能体审阅校验与 Git hooks 安装脚本
├── docs/                     # 架构、协议、标定上车、测试验证与子模块专题文档
├── User_Config/              # OpenOCD 调试器配置（daplink.cfg / stlink.cfg）
├── dm02_test.ioc             # STM32CubeMX 工程文件
├── CMakeLists.txt            # ARM GCC CMake 构建配置（CMakePresets.json 提供 Debug/Release 预设）
├── openocd.cfg               # 默认 CMSIS-DAP 烧录配置
└── 资料.7z                   # 硬件参考资料包（Git LFS 跟踪）
```

## 快速开始

### 1. 构建 STM32 固件

依赖：`CMake >= 4.0`、`Ninja`、`arm-none-eabi-gcc/g++`。在干净目录配置并编译链接：

```powershell
cmake -S . -B build/verify -G Ninja -DCMAKE_BUILD_TYPE=Debug "-DCMAKE_TOOLCHAIN_FILE=cmake/gcc-arm-none-eabi.cmake"
cmake --build build/verify --parallel 2
```

或使用预设（仅在 `build/Debug` 缓存路径与当前目录一致时使用）：

```powershell
cmake --preset Debug
cmake --build --preset Debug --parallel 2
```

产物位于构建目录下的 `dm02_test.elf.elf`、`dm02_test.hex`、`dm02_test.bin`。

### 2. 使用 OpenOCD 烧录 DM-MC02

使用 CMSIS-DAP（[openocd.cfg](openocd.cfg)）：

```powershell
openocd -f openocd.cfg -c "program build/verify/dm02_test.elf.elf verify reset exit"
```

使用 ST-Link 可将 `-f openocd.cfg` 替换为 `-f User_Config/stlink.cfg`。

### 3. 运行本地验证测试（无需硬件）

```powershell
# Python 单元测试（仓库策略 + 协议 + 视觉 + YOLO 混合 + 双串口传输）
python -m unittest discover -s tests -v

# 固件宿主模拟测试（需本机 g++ / MinGW-w64）
python tests/firmware/run_rtos_drive.py
python tests/firmware/run_drv_uart.py
python tests/firmware/run_drv_can.py

# 暂存区仓库策略检查（提交/推送前必跑）
python scripts/check_repository.py --staged
```

更多单模块 C++ 测试与 BMI088 驱动测试命令见 [docs/testing-and-verification.md](docs/testing-and-verification.md)。

### 4. 部署 MaixCAM 视觉程序

将 `maixcam/` 拷贝至 MaixCAM 设备（或按 `maixcam/app.yaml` 通过 MaixVision 打包安装为独立 App），把量化后的 `.mud` 与 `.cvimodel` 拷贝至 `/root/models/`，然后启动：

```bash
# 模块方式启动（在 maixcam/ 上一级目录）
python3 -m maixcam.main

# 直接脚本或 MaixCAM 桌面 App 方式启动
python3 /maixapp/apps/<app_name>/main.py
```

详见 [maixcam/README.md](maixcam/README.md) 与 [docs/calibration-and-bringup.md](docs/calibration-and-bringup.md)。

## 文档导航

| 文档 | 内容说明 |
| --- | --- |
| [docs/rescue-architecture.md](docs/rescue-architecture.md) | 整车软硬件架构、竞赛红线约束、引脚/供电映射、RTOS 任务分配、状态机与分阶段验收清单 |
| [docs/protocol-v1.md](docs/protocol-v1.md) | MaixCAM ↔ DM-MC02 二进制协议 v1 完整规范（帧格式、5 类消息字节布局、标志位定义、双串口切换与安全握手机制） |
| [docs/calibration-and-bringup.md](docs/calibration-and-bringup.md) | 硬件接线与供电红线、台架首次上电与舵机/底盘/视觉标定步骤、赛场 3 分钟调试清单及故障排查表 |
| [docs/testing-and-verification.md](docs/testing-and-verification.md) | 固件编译、桌面宿主仿真测试、单模块 C++ 测试、Python 测试、CI 流水线及软/硬件验证边界说明 |
| [maixcam/README.md](maixcam/README.md) | MaixCAM 触屏交互、双串口连接、YOLO11n/6 类模型 + LAB 混合视觉、采图工具与 INT8 量化部署 |
| [docs/battery-monitor.md](docs/battery-monitor.md) | 6S 电池电压 ADC DMA 采样、WS2812 电量映射、欠压锁死策略与历史实测记录 |
| [docs/rtos-migration.md](docs/rtos-migration.md) | STM32CubeMX FreeRTOS 迁移基线、任务栈与中断优先级配置、CubeMX CLI 已知路径问题说明 |
| [CONTRIBUTING.md](CONTRIBUTING.md) | 两人协作流程、本地 Git hooks、Git LFS 资料包规范、高风险路径与 `agent-review` 记录格式 |
| [AGENTS.md](AGENTS.md) | 智能体协作规则唯一正文 |
