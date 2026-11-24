#!/bin/bash
DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"
cd "$DIR"

echo "=============================================================================="
echo "    ESP32-S3 固件一键烧录与驱动预装系统"
echo "=============================================================================="

PYTHON_CMD=""
for cmd in python3 python; do
    if command -v $cmd >/dev/null 2>&1; then
        PYTHON_CMD=$cmd
        break
    fi
done

if [ -z "$PYTHON_CMD" ]; then
    echo "[错误] 未检测到 Python 3，请先安装 Python 3 环境后再运行！"
    read -p "按回车键退出..."
    exit 1
fi

echo "[√] 使用 Python 环境: $($PYTHON_CMD --version) ($PYTHON_CMD)"
echo ""

SCRIPT_FILE=""
if [ -f "$DIR/flash_auto.py" ]; then
    SCRIPT_FILE="$DIR/flash_auto.py"
else
    SCRIPT_FILE=$(find "$DIR" -name "flash_auto.py" 2>/dev/null | head -n 1)
fi

if [ -z "$SCRIPT_FILE" ]; then
    echo "[错误] 未找到 flash_auto.py！"
    read -p "按回车键退出..."
    exit 1
fi

$PYTHON_CMD "$SCRIPT_FILE" "$@"
echo ""
read -p "按回车键退出..."
