#!/bin/bash
# ==============================================================================
# 车道保持系统 — 一键启动脚本
# ==============================================================================
# 适用平台: NVIDIA Jetson Nano / Ubuntu 18.04 + ROS Noetic
#
# 使用方法:
#     bash start.sh
#     或
#     chmod +x start.sh && ./start.sh
#
# 功能:
#     1. 后台启动底盘控制程序（独立模式，通过文件共享舵机值）
#     2. 后台启动车道保持主程序
#     3. Ctrl+C 时自动终止所有子进程
# ==============================================================================

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
SERVO_FILE="$HOME/LKA_System/servo_position.txt"
CHASSIS_PID=""
LKS_PID=""

# -------------------------------------------------------------------
# 信号处理：捕获 Ctrl+C，安全退出
# -------------------------------------------------------------------
cleanup() {
    echo ""
    echo "=============================================="
    echo "  正在关闭车道保持系统..."
    echo "=============================================="

    if [ -n "$LKS_PID" ] && kill -0 "$LKS_PID" 2>/dev/null; then
        echo "  → 停止车道保持程序 (PID: $LKS_PID)"
        kill -TERM "$LKS_PID" 2>/dev/null
        wait "$LKS_PID" 2>/dev/null
    fi

    if [ -n "$CHASSIS_PID" ] && kill -0 "$CHASSIS_PID" 2>/dev/null; then
        echo "  → 停止底盘控制程序 (PID: $CHASSIS_PID)"
        kill -TERM "$CHASSIS_PID" 2>/dev/null
        wait "$CHASSIS_PID" 2>/dev/null
    fi

    echo "  系统已安全关闭"
    exit 0
}

trap cleanup SIGINT SIGTERM

# -------------------------------------------------------------------
# 准备工作
# -------------------------------------------------------------------
echo "=============================================="
echo "  车道保持系统 (Lane Keeping System)"
echo "  睿驰科技 智能小车实验平台"
echo "=============================================="
echo ""

# 创建工作目录
mkdir -p "$HOME/LKA_System"

# 检查 Python3 是否可用
if ! command -v python3 &> /dev/null; then
    echo "[ERROR] 未找到 python3，请安装 Python 3.6+"
    exit 1
fi

# 检查必要的 Python 包
echo "[INFO] 检查 Python 依赖..."
python3 -c "import cv2" 2>/dev/null || {
    echo "[WARN] opencv-python 未安装，请执行: pip3 install opencv-python"
}
python3 -c "import numpy" 2>/dev/null || {
    echo "[WARN] numpy 未安装，请执行: pip3 install numpy"
}
python3 -c "import serial" 2>/dev/null || {
    echo "[WARN] pyserial 未安装，请执行: pip3 install pyserial"
}

# 设置串口权限
if [ -e "/dev/ttyTHS1" ]; then
    echo "[INFO] 设置串口权限 /dev/ttyTHS1"
    sudo chmod 666 /dev/ttyTHS1 2>/dev/null || {
        echo "[WARN] 无法设置串口权限，请手动执行: sudo chmod 666 /dev/ttyTHS1"
    }
fi

echo ""

# -------------------------------------------------------------------
# 方式 1: 一体化启动（推荐）
#     lks_main.py 内部集成了底盘控制，直接运行即可
# -------------------------------------------------------------------
echo "[INFO] 启动车道保持系统（一体化模式）..."
echo "[INFO] 工作目录: $SCRIPT_DIR"
echo ""

cd "$SCRIPT_DIR"

python3 lks_main.py &
LKS_PID=$!

echo "[INFO] 车道保持系统已启动 (PID: $LKS_PID)"
echo "[INFO] 按 Ctrl+C 退出..."
echo ""

# 等待主程序结束
wait $LKS_PID

echo "[INFO] 程序已退出"
