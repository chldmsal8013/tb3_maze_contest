#!/bin/bash
# 연습 월드 + lv4 로봇 + floor_detector + floor_slam 연동 확인 (미로 밖 평지에서 주행)
S=/tmp/claude-1000/s/041896248224/scratchpad; cd $S
source /usr/share/gazebo/setup.sh; source /opt/ros/humble/setup.bash; source ~/turtlebot3_ws/install/setup.bash; source $S/ws/install/setup.bash
export ROS_DOMAIN_ID=89 GAZEBO_MASTER_URI=http://127.0.0.1:23459 TURTLEBOT3_MODEL=burger
rm -rf $S/out2 ~/.ros/floor_slam
ros2 launch tb3_maze lv4_env.launch.py gui:=false > $S/env.log 2>&1 &
for i in $(seq 1 40); do ros2 service list 2>/dev/null | grep -q /spawn_entity && break; sleep 1; done
ros2 run gazebo_ros spawn_entity.py -entity burger -file $S/robot/turtlebot3_burger_lv4.sdf -x -10 -y -10 -z 0.01 -Y 0 2>&1 | tail -1
ros2 launch turtlebot3_gazebo robot_state_publisher.launch.py use_sim_time:=true > $S/rsp.log 2>&1 &
ros2 run tb3_maze floor_detector --ros-args -p use_sim_time:=true > $S/fd2.log 2>&1 &
ros2 run tb3_maze floor_slam --ros-args -p use_sim_time:=true -p team:=test -p maze:=tower -p out_dir:=$S/out2 -p save_period:=3.0 > $S/fs2.log 2>&1 &
sleep 6
st(){ timeout 3 ros2 topic echo --once /floor_status --field data 2>/dev/null | head -1 | cut -c1-110; }
echo "정지:"; st
timeout 15 ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}, angular: {z: 0.3}}" > /dev/null 2>&1
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}" > /dev/null 2>&1
sleep 3; echo "주행 후:"; st
echo "--- /map 발행:"; timeout 6 ros2 topic echo --once /map --field info.width 2>/dev/null | head -1
echo "--- detector"; cat $S/fd2.log; echo "--- floor_slam"; cat $S/fs2.log
# 정리: floor_slam 먼저 TERM (cartographer 를 스스로 정리) → 나머지
pkill -TERM -f "lib/tb3_maze/floor_slam"; sleep 6
kill -TERM $(jobs -p) 2>/dev/null; sleep 2
pkill -TERM -f "lib/tb3_maze/(floor_detector|scan_degrade)"; pkill -TERM -f "__node:=robot_state_publisher"
pkill -KILL -f "gzserver .*maze_tower_student.world"; sleep 1
pgrep -af "gzserver|lib/tb3_maze|robot_state_publisher|cartographer" || echo 정리됨
