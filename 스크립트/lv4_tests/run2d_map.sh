#!/bin/bash
# 2D 시험 + 간이 지도 (frontier 탐색용). 인자: seed rows cols cell limit [domain offset]
S=/tmp/claude-1000/s/041896248224/scratchpad
source /opt/ros/humble/setup.bash; source ~/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=$((100 + ${6:-0}))
python3 $S/simple_mapper.py --ros-args -p use_sim_time:=true > $S/map_$1_$4.log 2>&1 &
MAPPER=$!
ros2 run tb3_maze lv4_explorer --ros-args -p use_sim_time:=true > $S/fx_$1_$4.log 2>&1 &
EXP=$!
python3 $S/sim2d.py $1 $2 $3 $4 $5 4 2>&1 | grep RESULT
for p in $(ps -eo pid,args | grep -E "lib/tb3_maze/lv4_explorer --ros-args -p use_sim_time:=true$" | grep -v grep | awk '{print $1}'); do :; done
pkill -TERM -P $EXP 2>/dev/null; kill -TERM $EXP $MAPPER 2>/dev/null; sleep 1
