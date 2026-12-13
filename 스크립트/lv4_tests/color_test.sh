#!/bin/bash
# 색 판 시험 월드: 빨강 (1.0,0.3) 0.6 · 초록 (0.8,-0.7) 0.48 · 빨강 (0.5,1.2) 0.6 · 초록(먼 것) (3.0,0) · 주황 벽 · 회색 벽
S=/tmp/claude-1000/s/041896248224/scratchpad; cd $S
source /usr/share/gazebo/setup.sh; source /opt/ros/humble/setup.bash; source ~/turtlebot3_ws/install/setup.bash; source ~/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=91 GAZEBO_MASTER_URI=http://127.0.0.1:23471 TURTLEBOT3_MODEL=burger_cam
rm -rf $S/color_out; mkdir -p $S/color_out
ros2 launch gazebo_ros gzserver.launch.py world:=$S/color_test.world > $S/c_env.log 2>&1 &
GZ=$!
for i in $(seq 1 40); do ros2 service list 2>/dev/null | grep -q /spawn_entity && break; sleep 1; done
ros2 run gazebo_ros spawn_entity.py -entity bc -file ~/.ros/turtlebot3_burger_cam_lv4.sdf -x 0 -y 0 -z 0.01 -Y 0 2>&1 | tail -1
ros2 launch turtlebot3_gazebo robot_state_publisher.launch.py use_sim_time:=true > $S/c_rsp.log 2>&1 &
RSP=$!
ros2 run tf2_ros static_transform_publisher --frame-id map --child-frame-id odom --ros-args -p use_sim_time:=true > $S/c_tf.log 2>&1 &
TF=$!
ros2 run tb3_maze floor_color --ros-args -p use_sim_time:=true -p save_dir:=$S/color_out > $S/c_fc.log 2>&1 &
FC=$!
sleep 5
python3 - <<'PY'
import json, time, math, rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from sensor_msgs.msg import Image
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
rclpy.init(); n = Node('color_driver'); st = {}
lat = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
n.create_subscription(String, '/color_marks', lambda m: st.__setitem__('m', json.loads(m.data)), lat)
n.create_subscription(Image, '/camera/image_raw', lambda m: st.__setitem__('img', (m.width, m.height, m.encoding)), qos_profile_sensor_data)
pub = n.create_publisher(Twist, '/cmd_vel', 10)
def drive(v, w, sec):
    t0 = time.time()
    while time.time() - t0 < sec:
        c = Twist(); c.linear.x, c.angular.z = float(v), float(w); pub.publish(c); rclpy.spin_once(n, timeout_sec=0.05)
drive(0, 0, 3); print('카메라', st.get('img'), flush=True)
print('정지 상태 표시:', st.get('m'), flush=True)
drive(0, 0.6, 11); drive(0, 0, 2)          # 제자리 한 바퀴
print('한 바퀴 후 표시:', json.dumps(st.get('m'), ensure_ascii=False), flush=True)
PY
kill -TERM $FC $TF $RSP 2>/dev/null; sleep 1; kill -TERM $GZ 2>/dev/null; sleep 2
for p in $(ps -eo pid,args | grep -E "gzserver .*color_test|gzclient" | grep -v grep | awk '{print $1}'); do kill -KILL $p; done
cut -c40- $S/c_fc.log; ls $S/color_out
