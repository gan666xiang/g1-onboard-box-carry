#!/usr/bin/env bash
# Start/stop lightweight Livox Mid-360 FAST-LIO2 localization + UDP pose bridge for g1_box_carry.
# Usage:
#   ./start_lidar_odom.sh         # Start in background and verify live UDP pose
#   ./start_lidar_odom.sh --stop  # Stop all Mid-360 LIO & bridge processes
#   ./start_lidar_odom.sh --status # Check if live Mid-360 LIO UDP pose is arriving

set -euo pipefail
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
LOG_LIO="/tmp/g1_mid360_lio.log"
LOG_BRIDGE="/tmp/g1_mid360_bridge.log"
PID_FILE="/tmp/g1_mid360_lio.pids"

stop_all() {
    if [[ -f "$PID_FILE" ]]; then
        while read -r pid; do
            [[ -n "$pid" ]] && kill "$pid" 2>/dev/null || true
        done < "$PID_FILE"
        rm -f "$PID_FILE"
    fi
    pkill -f "^python3 .*lidar_pose_bridge\.py" 2>/dev/null || true
    pkill -f "roslaunch .*mid360_lio\.launch" 2>/dev/null || true
    pkill -x "moto_map_builder" 2>/dev/null || true
    pkill -x "livox_ros_driver2_node" 2>/dev/null || true
    sleep 0.5
    echo "[LIDAR-LIO] 已停止 Mid-360 激光定位服务。"
}

check_udp() {
    python3 - <<'PY'
import json, math, socket, sys
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
try:
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
except Exception:
    pass
s.bind(("127.0.0.1", 18765))
s.settimeout(2.0)
try:
    data, _ = s.recvfrom(4096)
    d = json.loads(data.decode("utf-8"))
    print(f"[LIDAR-LIO] 在线! pos=({d['x']:+.3f}, {d['y']:+.3f}, {d['z']:+.3f})m | yaw={math.degrees(d['yaw']):+.1f}deg")
    sys.exit(0)
except socket.timeout:
    print("[LIDAR-LIO] 未收到 UDP 18765 定位数据。")
    sys.exit(1)
PY
}

if [[ "${1:-}" == "--stop" ]]; then
    stop_all
    exit 0
fi

if [[ "${1:-}" == "--status" ]]; then
    check_udp
    exit $?
fi

# Clean any stale instance first
stop_all >/dev/null 2>&1 || true
mkdir -p /tmp/g1_box_carry_lio

set +u
source /opt/ros/noetic/setup.bash
source /home/unitree/G1NVA/G1Nav2D/devel/setup.bash
source /home/unitree/g1_moto_nav_ws/devel/setup.bash --extend
set -u

export OPENBLAS_NUM_THREADS=1
export OMP_NUM_THREADS=1

echo "[LIDAR-LIO] 正在启动 Livox Mid-360 驱动 + FAST-LIO2 (无相机冲突，机器人请保持静止 2 秒初始化)..."
nohup roslaunch "$DIR/mid360_lio.launch" </dev/null >"$LOG_LIO" 2>&1 &
PID_LAUNCH=$!
sleep 2.0

nohup python3 "$DIR/lidar_pose_bridge.py" </dev/null >"$LOG_BRIDGE" 2>&1 &
PID_BRIDGE=$!

printf "%s\n%s\n" "$PID_LAUNCH" "$PID_BRIDGE" > "$PID_FILE"

echo "[LIDAR-LIO] 等待雷达-IMU初始化完成 (最长 12 秒)..."
for i in $(seq 1 6); do
    if check_udp; then
        echo "[LIDAR-LIO] 启动成功！现在运行 7_test_return_home.py 或 6_follow_and_carry.py 将自动使用厘米级激光雷达定位。"
        echo "[LIDAR-LIO] 停止命令: ./start_lidar_odom.sh --stop"
        exit 0
    fi
done

echo "[LIDAR-LIO] 启动超时，请检查日志: $LOG_LIO 和 $LOG_BRIDGE"
tail -n 20 "$LOG_LIO" "$LOG_BRIDGE" 2>/dev/null || true
exit 1
