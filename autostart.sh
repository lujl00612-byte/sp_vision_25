#!/bin/bash
set -e

# NUC 上由 rm 的桌面会话调用。模型、配置和日志均使用工程根目录的相对路径。
cd /home/rm/sp_vision_25
mkdir -p logs
exec >>"logs/autostart-$(date +%F).log" 2>&1
echo "[$(date -Is)] Starting auto_aim_debug_mpc"

if [[ -z ${DISPLAY:-} && -z ${WAYLAND_DISPLAY:-} ]]; then
    echo "No graphical session for OpenCV windows."
    exit 1
fi

# 保持锁直到程序退出。按 q 退出后不自动重启。
exec 9>logs/auto_aim_debug_mpc.lock
if ! flock -n 9; then
    echo "Cannot acquire the startup lock. Check for an existing instance."
    exit 1
fi

test -x ./build/auto_aim_debug_mpc || { echo "Missing executable build/auto_aim_debug_mpc"; exit 1; }
test -r configs/standard3.yaml || { echo "Cannot read configs/standard3.yaml"; exit 1; }
exec ./build/auto_aim_debug_mpc configs/standard3.yaml
