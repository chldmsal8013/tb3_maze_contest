#!/bin/bash
# 레벨 1~3 한 번 주행: 미로 + 심판 (화면 없이) + path_follower_humble. 레벨 4 와 따로 돌도록 도메인 · Gazebo 포트를 다르게.
# 사용: bash run_level.sh <maze> [제한초] [path_follower 추가 인자...]
#   예: bash run_level.sh maze_practice 300
MAZE=${1:-maze_practice}; LIMIT=${2:-400}; shift 2 2>/dev/null
source /opt/ros/humble/setup.bash; source ~/turtlebot3_ws/install/setup.bash; source ~/ros2_ws/install/setup.bash
source /usr/share/gazebo/setup.sh
export ROS_DOMAIN_ID=${DOMAIN:-77} GAZEBO_MASTER_URI=http://127.0.0.1:${GZ_PORT:-23500} TURTLEBOT3_MODEL=${MODEL:-burger}
RUN=/home/kumoh/ros2_26/lv123_runs/$(date +%Y%m%d_%H%M%S)_$MAZE; mkdir -p $RUN; echo "$RUN"
ros2 launch tb3_maze maze.launch.py maze:=$MAZE gui:=false auto_reset:=false team:=test > $RUN/maze.log 2>&1 &
L=$!
# 심판 상태 기록
python3 - "$RUN" "$LIMIT" > $RUN/status.log 2>&1 <<'PY' &
import sys, time, rclpy
from rclpy.node import Node
from std_msgs.msg import String
rclpy.init(); n = Node('lv123_watch'); t0 = time.time()
def cb(m): print('%6.1f %s' % (time.time() - t0, m.data), flush=True)
n.create_subscription(String, '/maze_status', cb, 10)
try:
    while time.time() - t0 < float(sys.argv[2]) + 60: rclpy.spin_once(n, timeout_sec=0.5)
except Exception:
    pass
PY
W=$!
sleep 25
ros2 run tb3_maze path_follower_humble --ros-args -p use_sim_time:=true -p maze:=$MAZE "$@" > $RUN/follower.log 2>&1 &
F=$!
for i in $(seq 1 $LIMIT); do
  sleep 1
  if grep -qE "탈출 성공|시간 초과" $RUN/status.log 2>/dev/null; then sleep 3; break; fi
done
kids() { for p in "$@"; do echo $p; pgrep -P $p | while read c; do kids $c; done; done; }
ALL=$(kids $F $L $W); kill -INT $ALL 2>/dev/null; sleep 4; kill -TERM $ALL 2>/dev/null; sleep 2; kill -KILL $ALL 2>/dev/null
echo "=== 심판"; cat $RUN/status.log | cut -c1-200 | tail -15
echo "=== follower 마지막"; tail -5 $RUN/follower.log | cut -c1-200
