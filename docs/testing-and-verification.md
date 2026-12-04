# 构建、宿主仿真测试与验证规范

本项目遵循 [AGENTS.md](../AGENTS.md) 中的验证原则：**严格区分“桌面编译与宿主模拟通过”与“真实硬件上板通过”**。本文档汇总所有本地构建命令、自动测试套件、CI 检查项以及需要实车完成的硬件验证范围。

---

## 1. 固件交叉编译与链接检查

固件目标为 `dm02_test.elf`（`STM32H723VGTx`，Cortex-M7 硬浮点 `-mfloat-abi=hard -mfpu=fpv4-sp-d16`），使用 `CMake >= 4.0`、`Ninja` 和 `arm-none-eabi-gcc/g++`。

建议每次验证使用独立干净构建目录，避免旧缓存残留：

```powershell
cmake -S . -B build/verify -G Ninja -DCMAKE_BUILD_TYPE=Debug "-DCMAKE_TOOLCHAIN_FILE=cmake/gcc-arm-none-eabi.cmake"
cmake --build build/verify --parallel 2
```

链接阶段已开启 `--print-memory-usage`，输出中的 `FLASH` 与 `RAM_D1` 占用可直接用于评估内存变化；构建后会自动生成 `dm02_test.hex` 与 `dm02_test.bin`。

---

## 2. Python 测试套件（无需硬件）

在仓库根目录执行：

```powershell
python -m unittest discover -s tests -v
```

包含以下测试模块：

| 测试文件 | 覆盖范围 |
| --- | --- |
| [tests/test_repository_guards.py](../tests/test_repository_guards.py) | `check_repository.py` 凭据扫描、禁传构建产物、LFS 资料包指针校验与 `pre_push.py` 分支保护 |
| [tests/test_agent_review.py](../tests/test_agent_review.py) | `check_agent_review.py` 高风险路径识别、SHA 一致性与 `agent-review` JSON 格式校验 |
| [tests/test_maixcam_protocol_and_vision.py](../tests/test_maixcam_protocol_and_vision.py) | 二进制协议 v1 编解码与重同步、远/近视规则与半区匹配、卸货基线与确认、16×12 去均值打滑估计、触屏 UI 锁定逻辑 |
| [tests/test_maixcam_yolo_hybrid.py](../tests/test_maixcam_yolo_hybrid.py) | YOLO 跨类冲突 fail-closed 规则、6 类安全区黑线分隔与前缘紫坡提取、`dual_buff` 帧对齐、LAB 兜底、独立启动与采图脚本、`DualSerialTransport` USB/UART 热切与重连 |

---

## 3. 固件 C/C++ 宿主仿真测试（需本机 `g++` / `gcc`）

宿主测试直接编译真实固件源码并配合寄存器/HAL 级别 Mock 运行，用于高覆盖验证并发竞态、故障联锁与状态机边界。

### 3.1 Python 驱动的集成测试运行器

```powershell
# 1. FreeRTOS 控制任务集成测试（21 个子场景：按键消抖、冷启动舵机、CAN Bus-Off、
#    倒车停稳 TXBTO+FIFO 边界、UART/USB 双通道隔离与切换、溢出与竞态栅栏等）
python tests/firmware/run_rtos_drive.py

# 2. drv_uart 真实源码测试（HT 保护、HAL DMA ERROR DeInit/Init 恢复、卡死锁存与 TX 门控）
python tests/firmware/run_drv_uart.py

# 3. drv_can 真实源码测试（FDCAN PSR.BO/IR.BO 实时检测、Bus-Off 进入与恢复区分、ISR 锁存消费）
python tests/firmware/run_drv_can.py

# 4. BMI088 真实驱动与 EKF 测试（需指向 CMSIS-DSP MatrixFunctions 源码目录）
python tests/firmware/run_bmi088.py --dsp-source <CMSIS-DSP/Source/MatrixFunctions>
```

### 3.2 单模块 C++ 单元测试

各算法与状态机模块可在桌面独立编译执行（均不参与 STM32 固件链接；Windows MinGW 下建议加 `-static` 以免缺少运行时 DLL，PowerShell 5.1 下请分行执行，不要使用 `&&`）：

```powershell
New-Item -ItemType Directory -Force build/unit-tests | Out-Null

# 6S 电池电压监测与欠压锁死
g++ -std=c++17 -Wall -Wextra -Werror -I User_File tests/firmware/test_battery.cpp -o build/unit-tests/test_battery.exe -static
.\build\unit-tests\test_battery.exe

# 50 Hz 舵机软限位、缓动限速与到位计时
g++ -std=c++17 -Wall -Wextra -Werror -I User_File tests/firmware/test_servo.cpp User_File/2_Device/Servo/dvc_servo.cpp -o build/unit-tests/test_servo.exe -static
.\build\unit-tests\test_servo.exe

# 原版 1 m 定距直行与单轮 LADRC
g++ -std=c++17 -Wall -Wextra -Werror -I User_File tests/firmware/test_straight_drive.cpp User_File/3_Robot/Drive/straight_drive.cpp -o build/unit-tests/test_straight_drive.exe -static
.\build\unit-tests\test_straight_drive.exe

# 差速底盘速度/定距/定角控制与堵转检测
g++ -std=c++17 -Wall -Wextra -Werror -I User_File tests/firmware/test_chassis_drive.cpp User_File/3_Robot/Drive/chassis_drive.cpp User_File/3_Robot/Drive/straight_drive.cpp -o build/unit-tests/test_chassis_drive.exe -static
.\build\unit-tests\test_chassis_drive.exe

# 二进制串口协议 v1 编解码、CRC16 与流式解析重同步
g++ -std=c++17 -Wall -Wextra -Werror -I User_File tests/firmware/test_rescue_protocol.cpp User_File/1_Middleware/Protocol/rescue_protocol.cpp -o build/unit-tests/test_rescue_protocol.exe -static
.\build\unit-tests\test_rescue_protocol.exe

# 完整比赛状态机（首单单绿、红线拦截、脱困预算、到位代号握手与倒车安全走廊）
g++ -std=c++17 -Wall -Wextra -Werror -I User_File tests/firmware/test_rescue_mission.cpp User_File/3_Robot/Mission/rescue_mission.cpp User_File/1_Middleware/Protocol/rescue_protocol.cpp -o build/unit-tests/test_rescue_mission.exe -static
.\build\unit-tests\test_rescue_mission.exe
```

> 在 Linux/macOS 下去掉 `-static` 与 `.exe` 后缀并改用 `./build/unit-tests/...` 执行即可。

---

## 4. 仓库策略与 CI 流水线

提交或推送前必须检查暂存区是否符合安全与存储策略：

```powershell
python scripts/check_repository.py --staged
```

GitHub Actions 工作流（[.github/workflows/ci.yml](../.github/workflows/ci.yml)）在每个 PR 上强制运行三项必需检查：

1. **`Agent review record`**：运行 `scripts/check_agent_review.py`，判定相对基线的完整 diff 是否触及高风险路径；若触及，校验 PR 正文中的 `agent-review` JSON 记录是否与当前 `head_sha`/`base_sha` 匹配且结论为 `pass`（普通文档修改如根 `README.md`、`docs/` 无需独立审阅记录）。
2. **`Repository policy`**：运行 `python -m unittest discover -s tests -v` 并对 `HEAD` 及 PR 中的每个中间提交执行 `scripts/check_repository.py`。
3. **`Firmware build`**：在干净 Ubuntu 24.04 容器内安装 `ninja-build`、`gcc-arm-none-eabi`、`cmake>=4.0`，执行 `cmake --preset Debug` 与 `cmake --build --preset Debug --parallel 2`。

---

## 5. 桌面验证与实车硬件验证边界

以下行为**无法仅凭编译和宿主测试证明**，每次涉及硬件参数或底层驱动改动后必须在实车完成对应验证并如实记录在 PR 中：

- 6S 实电分压精度（万用表核对）、`21.6 V` 变红、`19.8 V` 以下断轨锁死及电源压降。
- `PE9` / `PA0` 真实 PWM 周期（`20 ms`）、上电无毛刺、`PC15` 在欠压时关断、双舵机起步时排针 5 V 的电流和压降，以及机械限位余量。
- 实车 USB-C CDC（MaixCAM Host `/dev/ttyACM*`）与 `USART1` 热拔插、断线 `300 ms` 停轮与 20 Hz 遥测吞吐。
- 履带在真实场地的滑移特性、越过 `300×60×10 mm` 减速带与 `20 mm` 紫色斜坡的推距/扭矩裕量。
- 现场光照下的 YOLO11n INT8 推理帧率、误检率、近视 ROI 对齐精度与首单/混运整轮闭环成功率。
