#!/bin/bash
# 2D 시험 한 번: sim2d + lv4_explorer (use_sim_time). 인자: seed rows cols cell limit
S=/tmp/claude-1000/s/041896248224/scratchpad
source /opt/ros/humble/setup.bash; source ~/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=$((90 + ${6:-0}))
ros2 run tb3_maze lv4_explorer --ros-args -p use_sim_time:=true > $S/nx_$1_$4.log 2>&1 &
EXP=$!
python3 $S/sim2d_noent.py $1 $2 $3 $4 $5 4 2>&1 | grep RESULT
pkill -TERM -P $EXP 2>/dev/null; kill -TERM $EXP 2>/dev/null; sleep 1
