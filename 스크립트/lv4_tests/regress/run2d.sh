#!/bin/bash
# 2D 회귀 시험 (스크래치패드가 지워져 lv4_tests/regress 로 다시 만듦). 인자: seed rows cols cell limit [domain offset]
# 지도 탐색(frontier)용 간이 지도 + 레벨 4 와 같은 탐색 설정
D=/home/kumoh/ros2_26/lv4_tests/regress
source /opt/ros/humble/setup.bash; source ~/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=$((100 + ${6:-0}))
python3 $D/simple_mapper.py --ros-args -p use_sim_time:=true > $D/map_$1_$4.log 2>&1 &
MAPPER=$!
ros2 run tb3_maze lv4_explorer --ros-args -p use_sim_time:=true -p use_vwalls:=false -p t_unknown_w:=3.0 -p f1_frontier:=true > $D/ex_$1_$4.log 2>&1 &
EXP=$!
python3 $D/sim2d.py $1 $2 $3 $4 $5 4 2>&1 | grep RESULT
pkill -TERM -P $EXP 2>/dev/null; kill -TERM $EXP $MAPPER 2>/dev/null; sleep 1
