# MaixCAM 触屏版视觉与选边程序（支持 YOLO11n + 轻量 LAB 混合模式）

本目录为运行在 **MaixCAM 触屏版（SG2002 / MaixPy v4）** 上的视觉识别、触屏选边/出发区设置与双串口通信程序（同时保留 **USB-C CDC `/dev/ttyACM*`** 与 **`UART1` `/dev/ttyS1`**），与 DM-MC02 STM32 固件共用协议 v1。

## 1. 硬件连接（双串口二选一，固件与 MaixCAM 均默认自动适配）

### 方式 A：USB-C 直连（USB CDC 虚拟串口）
- MaixCAM 切至 **USB Host 模式**，用 USB-C 数据线连接 DM-MC02 的 USB-C 口，系统识别出 `/dev/ttyACM0` 后自动通信。
- DM-MC02 USB-C 口含单向防倒灌二极管 `D14`，**不会向 MaixCAM 反向供电**，MaixCAM 仍需独立供电。

### 方式 B：硬件串口 `UART1` ↔ DM-MC02 `USART1`

| MaixCAM 引脚 | DM-MC02 引脚 | 说明 |
| --- | --- | --- |
| `A19`（`UART1_TX`） | `PA10`（`USART1_RX`） | 3.3 V TTL |
| `A18`（`UART1_RX`） | `PA9`（`USART1_TX`） | 3.3 V TTL |
| `GND` | `GND` | 共地 |
| 独立 5V BEC | **不与 MC02 `USART1` 跨接供电** | 防止舵机堵转拉塌 MaixCAM 供电 |

> `maixcam/config.json` 中 `serial_mode` 默认为 `"auto"`（检测到 `/dev/ttyACM*` 优先走 USB，拔线或未连接 USB 时自动退回 `/dev/ttyS1` 并支持 USB 断线自动重连）；也可设为 `"usb"` 或 `"uart"` 强制锁定单一链路。触屏顶部 HUD 末尾会显示当前链路（`USB` / `UART`）。

## 2. 视觉后端模式（混合 YOLO 优先，一键回退 LAB）

在 `maixcam/config.json` 或赛前触屏右下角 `VIS:*` 按钮中可切换 3 种模式（发车锁定后禁止修改）：

| 模式 | 职责分工 | 适用场景 |
| --- | --- | --- |
| `hybrid`（默认推荐） | **YOLO NPU** 检绿/黑/橘/浅蓝块与对手车；**轻量 LAB** 检红/蓝安全区与紫坡边界，并在低头近视 ROI 内保留 **LAB 浅蓝危险块 ∨ 未知障碍兜底** | 陌生赛场光照、黑块阴影干扰、同色物块贴合计数 |
| `yolo` | YOLO 主检 + LAB 红/蓝区与紫坡（关闭近视 LAB 浅蓝/未知兜底） | 赛场地板反光严重、LAB 浅蓝/地板误报偏高时 |
| `lab` | 原始纯 LAB 流程（`extract_blobs_from_maix_image`） | 未部署模型或比赛现场物块外观与训练集偏差较大时的 3 分钟紧急回退 |

> 若未找到 `yolo_model_path`（默认 `/root/models/rescue_yolo11n.mud`，当前 `config.json` 示例指向 `/root/models/model_12344.mud`）且 `yolo_fallback_to_lab=true`，程序会自动安全回退至 `LAB(FB)` 并在触屏 HUD 琥珀色提示。

### 2.1 5 类与 6 类（含安全区）YOLO 表面模式

`config.json` 中的 `yolo_use_lab_surfaces` 控制红/蓝安全区与紫色斜坡的提取方式：

- **`yolo_use_lab_surfaces: true`（5 类纯物块/对手模型）**：YOLO 负责绿/黑/橘/浅蓝块与对手车，红/蓝安全区与紫坡全部由整帧 LAB 提取。
- **`yolo_use_lab_surfaces: false`（当前 `config.json` 默认，适配含 `red_zone` / `blue_zone` 的 6 类模型）**：
  - 保留 YOLO 输出的整框安全区，通过 `refine_yolo_zone_with_lab()` 在安全区内部用 LAB 精确定位 `20 mm` 黑色分隔条 `divider_x`（优先找左右色块间隙，回退查找中部竖直黑条），并在区域底缘 `20%~80%` 宽度内提取前向紫色斜坡条。
  - **绝不对已由 YOLO 模型覆盖的安全区类别回退到整帧 LAB**，避免场地外红墙、蓝凳等误触发虚假安全区；仅对模型未包含的表面类别（例如 6 类模型中未训练的 `purple_ramp`）按需调用 LAB。
  - 远视时在 `far_lane_roi` 内统计不能由地板、当前目标及己方区域/坡面颜色解释的像素；达到 `far_lane_min_pixels` 就触发停车告警，不要求认识对手车型。现场应在不同光照下用静止纸箱检查正前方和路边；颜色与地板相近的障碍仍可能漏检。
  - 近视围框/扫杆保留轻量检查。检测到安全区及坡面时，再按实际像素检查卸货区、坡带和推进走廊；发现未知物或浅蓝危险物会阻止开杆推进。YOLO 大框只扩展扫描范围，不能遮掉框内障碍。需在 MaixCAM 实测卸货阶段帧率和通信时效。

纯 LAB 或模型缺失回退时，如果四边紫框连成一块，只有垫子下缘实测到连续紫色横条才认作前坡。仅剩左右侧边不会授权卸货；两块垫子间形状完整的黑色分隔条不算货物，超出分隔条的附着物仍按障碍处理。

## 3. 部署与启动

将 `maixcam/` 目录完整拷贝至 MaixCAM（例如 `/root/rescue/maixcam/`，或按 [app.yaml](app.yaml) 通过 MaixVision 打包安装为独立 App `/maixapp/apps/<app_name>/`），模型文件（`.mud` 与 `.cvimodel` 同目录）拷贝至 `/root/models/`，然后任选以下方式启动：

```bash
# 方式 1：模块方式启动（在 maixcam/ 上一级目录）
python3 -m maixcam.main

# 方式 2：直接运行脚本 / MaixCAM 桌面 App 启动（支持任意 App 目录名，无需外层包名）
python3 /maixapp/apps/<app_name>/main.py
```

> 若通过 MaixVision 打包 App，请以 [app.yaml](app.yaml) 中的文件清单为准，确保同目录下包含 `main.py`、`config.py`、`config.json`、`protocol.py`、`serial_link.py`、`ui.py`、`vision.py`、`yolo.py`（以及可选采图脚本，不能只上传单个 `main.py`）。

右侧触屏按钮：
- `RED` / `BLUE`：选择本轮红/蓝方（DM-MC02 板载 WS2812 同步回显队色）。
- `Z1`~`Z4`：选择抽签出发区。
- `MODE`（`MATCH` / `BENCH 1M`）：切换正式比赛模式与原版 1 m 直行台架测试模式。
- `LOAD:1..3`：首单解锁后每趟物资混运上限（默认 `1`，稳定后再开 `2` 或 `3`）。
- `GATE` / `PITCH`：仅在 `BENCH 1M` 未发车时生效，用于台架核验右倒 L 杆开合和相机远/近俯仰端点。
- `VIS:HYB` / `VIS:YOLO` / `VIS:LAB`：赛前切换视觉后端（若模型缺失会显示 `VIS:LAB(FB)`）。

裁判发令后按下 DM-MC02 实体按键 `PA15`，MC02 锁定配置并启动比赛，触屏按钮随之自动锁定。完整通信协议与故障码排查见 [docs/protocol-v1.md](../docs/protocol-v1.md) 与 [docs/calibration-and-bringup.md](../docs/calibration-and-bringup.md)。

## 4. YOLO11n 数据采集、训练与 INT8 量化部署流程

### 4.1 在 MaixCAM 上采集实景数据

仓库提供两种等价启动方式：

```bash
# 方式 A：项目内启动（读取 config.json 分辨率作为近视尺寸，转调 capture_standalone.py）
python3 -m maixcam.capture_dataset

# 方式 B：单文件零依赖启动（可直接上传至 MaixVision 单独运行，无需拷贝其他 .py 文件）
python3 maixcam/capture_standalone.py
```

采图工具特性与保存目录（默认 `/root/rescue_dataset/`）：
- 相机一次性按高分辨率打开（默认 `FAR = 640×480`，`NEAR = 320×224`），切换远近档不重启 VI/VPSS。
- 保存路径：`/root/rescue_dataset/pos/pos_{far|near}_{ts_ms}_{seq:04d}.jpg` 与 `/root/rescue_dataset/neg/neg_{far|near}_{ts_ms}_{seq:04d}.jpg`。
- 右侧触屏按钮：`MODE:NEG / POS`（切换负/正样本目录）、`FAR 640 / NEAR 320`（切换视角标签与保存分辨率）、`SHOT`（单拍，绿框闪烁确认）、`AUTO:OFF/2HZ`（每 0.5 s 连拍）、`UNDO`（撤销删除本会话最近一张，红框闪烁确认）。

采样要点：
- 同时覆盖 **抬头远视（FAR）** 与 **低头近视（NEAR）**，以及不同色温/顶灯/侧窗光/阴影条件。
- 重点拍摄 **2~3 个同色或混色物块紧贴/半遮挡**、**物块压在红蓝区或紫坡上**、**浅蓝危险块只露一角** 的画面。
- 加入 15%~20% **纯负样本**（空地板、减速带、紫坡、车体履带阴影、围挡外人群脚步）。

### 4.2 PC 端训练与导出 ONNX

类别映射模板见 [yolo_dataset.yaml](yolo_dataset.yaml)（`0:green, 1:black, 2:orange, 3:cyan, 4:opponent`）。训练时务必**限制色相抖动 `hsv_h=0.01`**，避免绿/浅蓝、橘/红串类：

```bash
yolo detect train \
  model=yolo11n.pt \
  data=maixcam/yolo_dataset.yaml \
  imgsz=320 \
  epochs=120 \
  batch=32 \
  hsv_h=0.01 hsv_s=0.5 hsv_v=0.45 \
  degrees=8.0 translate=0.1 scale=0.4 fliplr=0.5

yolo export \
  model=runs/detect/train/weights/best.pt \
  format=onnx \
  imgsz=224,320 \
  opset=17 \
  simplify=True \
  dynamic=False
```

### 4.3 INT8 量化为 `.cvimodel` + `.mud`

使用 Sipeed **MaixHub 在线模型转换** 或本地 **TPU-MLIR** 将 ONNX 转为 SG2002（MaixCAM）INT8 模型：
- 从真实训练集抽取 **100~200 张**（涵盖远近视角与明暗光）作为 INT8 校准集。
- 将生成的 `rescue_yolo11n.mud` 与对应 `.cvimodel` 一并上传至 MaixCAM `/root/models/`。
- 在 `maixcam/config.json` 中确认：
  - `"frame_width": 320, "frame_height": 224`
  - `"vision_backend": "hybrid"`, `"yolo_arch": "yolo11"`, `"yolo_model_path": "/root/models/rescue_yolo11n.mud"`
  - `"yolo_dual_buff": false`（默认关闭以保证严格单帧同步；若追求更高帧率可设为 `true`，`main.py` 会自动把俯仰/开合杆到位排空深度 `+1` 并用上一帧图像对齐 LAB 与光流）。

## 5. 赛场 3 分钟调试标定

在 `maixcam/config.json`（若不存在可调用 `RescueVisionConfig().save(Path("maixcam/config.json"))` 生成）中快速核对：
1. `lab_thresholds`：混合模式下重点只需核对 **`red_zone`、`blue_zone`、`purple_ramp`**（以及近视兜底的 `cyan` 与 `arena_floor_lab`）；纯 `lab` 回退时才需全量标定。
2. `near_corral_roi`、`near_sweep_roi`、`near_drop_roi`、`near_ramp_band_y`：在低头近视档位下对齐实际围框、右倒 L 杆扫掠区及紫坡内沿像素区域（触屏预览会直接叠画 ROI 框与检测框）。
3. `material_half_on_left_red` / `material_half_on_left_blue`：核对本场红蓝安全区中“物资区/伤员区”的左右分布。
