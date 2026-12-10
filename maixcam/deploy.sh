#!/usr/bin/env bash
# 一键把 maixcam/ 部署到 MaixCAM，并注册为桌面 App。
#
# 用法:
#   bash maixcam/deploy.sh <MaixCAM_IP>               # 只安装，不自启
#   bash maixcam/deploy.sh <MaixCAM_IP> --autostart   # 安装 + 开机自启
#
# 前提: PC 与设备网络互通（USB 虚拟网卡或同一 WiFi），设备账号 root/root。
set -euo pipefail

DEVICE="${1:-}"
if [ -z "$DEVICE" ]; then
    echo "用法: bash $0 <MaixCAM_IP> [--autostart]"
    exit 1
fi
AUTOSTART=0
for arg in "$@"; do
    [ "$arg" = "--autostart" ] && AUTOSTART=1
done

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
APP_ID="$(sed -n 's/^id:[[:space:]]*//p' "$HERE/app.yaml" | head -1 | tr -d '\r')"
REMOTE_APP="/maixapp/apps/$APP_ID"
MODEL_PATH="$(sed -n 's/.*"yolo_model_path"[[:space:]]*:[[:space:]]*"\([^"]*\)".*/\1/p' "$HERE/config.json" | head -1)"
FILES="__init__.py main.py config.py config.json protocol.py serial_link.py ui.py vision.py yolo.py capture_dataset.py capture_standalone.py yolo_dataset.yaml app.yaml README.md"

echo "==> 目标设备 $DEVICE，应用 id=$APP_ID，安装目录 $REMOTE_APP"

echo "==> 连通性检查"
if ! ssh -o ConnectTimeout=5 -o StrictHostKeyChecking=accept-new "root@$DEVICE" "echo ok" >/dev/null 2>&1; then
    echo "!!! 连不上设备。先在设备『设置 -> 设备信息』里确认 IP，并确认 PC 能 ping 通。"
    exit 1
fi

echo "==> 建立目录"
ssh "root@$DEVICE" "mkdir -p '$REMOTE_APP' /root/models"

echo "==> 上传程序文件"
for f in $FILES; do
    if [ ! -f "$HERE/$f" ]; then
        echo "!!! 本地缺少文件: $f"
        exit 1
    fi
    scp -q "$HERE/$f" "root@$DEVICE:$REMOTE_APP/"
    echo "    $f"
done

echo "==> 校验模型 $MODEL_PATH"
if ssh "root@$DEVICE" "test -f '$MODEL_PATH'"; then
    echo "    存在"
    base="${MODEL_PATH%.mud}"
    if ssh "root@$DEVICE" "test -f '${base}.cvimodel'"; then
        echo "    ${base}.cvimodel 存在"
    else
        echo "    !!! 缺少 ${base}.cvimodel，YOLO 会加载失败并回退 LAB"
    fi
else
    echo "    !!! 设备上没有该模型，程序将以 LAB(FB) 兜底模式运行（功能可用，精度降级）"
fi

echo "==> 注册到 launcher (app.info)"
if ssh "root@$DEVICE" "cd /maixapp/apps && test -f gen_app_info.py"; then
    ssh "root@$DEVICE" "cd /maixapp/apps && python3 gen_app_info.py"
else
    echo "    !!! 设备上没有 /maixapp/apps/gen_app_info.py"
    echo "        改用 MaixVision 左下角『安装』按钮打包安装一次，或手动检查该脚本位置。"
fi

if [ "$AUTOSTART" = "1" ]; then
    echo "==> 设置开机自启"
    ssh "root@$DEVICE" "echo '$APP_ID' > /maixapp/auto_start.txt"
    echo "    已写入 /maixapp/auto_start.txt -> $APP_ID"
fi

echo
echo "完成。设备桌面应出现『救援视觉』图标，点开即运行。"
echo "退出应用回到 launcher: 按设备侧键。"
