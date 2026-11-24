#!/bin/bash
set -e
DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"
cd "$DIR"

echo "=============================================================================="
echo "    ESP32-S3 MicroPython 核心底层驱动上传与同步工具 (Mac / Linux)"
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
    exit 1
fi

echo "[√] 使用 Python 环境: $($PYTHON_CMD --version) ($PYTHON_CMD)"
echo ""
$PYTHON_CMD "$DIR/upload_drivers.py" "$@"
