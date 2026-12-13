#!/bin/bash
# 빈 월드에서 lv4 burger: IMU 자세 vs Gazebo 실제 자세 비교
S=/tmp/claude-1000/s/041896248224/scratchpad; cd $S
source /usr/share/gazebo/setup.sh; source /opt/ros/humble/setup.bash; source ~/turtlebot3_ws/install/setup.bash; source $S/ws/install/setup.bash
export ROS_DOMAIN_ID=89 GAZEBO_MASTER_URI=http://127.0.0.1:23458 TURTLEBOT3_MODEL=burger
MODEL=${1:-$S/robot/turtlebot3_burger_lv4.sdf}
ros2 launch gazebo_ros gzserver.launch.py world:=/tmp/claude-1000/s/041896248224/scratchpad/empty_state.world > $S/e_env.log 2>&1 &
for i in $(seq 1 30); do ros2 service list 2>/dev/null | grep -q /spawn_entity && break; sleep 1; done
ros2 run gazebo_ros spawn_entity.py -entity burger -file $MODEL -x 0 -y 0 -z 0.01 2>&1 | tail -1
cat > $S/cmp.py <<'PY'
import math, sys, time, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import Twist
def tilt(q):
    upz = 1 - 2 * (q.x * q.x + q.y * q.y); fz = 2 * (q.x * q.z - q.w * q.y)
    return math.degrees(math.acos(max(-1, min(1, upz)))), math.degrees(math.asin(max(-1, min(1, fz))))
rclpy.init(); n = Node('cmp'); st = {}
n.create_subscription(Imu, '/imu', lambda m: st.__setitem__('imu', tilt(m.orientation)), qos_profile_sensor_data)
def ms(m):
    if 'burger' in m.name:
        i = m.name.index('burger'); st['gz'] = tilt(m.pose[i].orientation); st['z'] = m.pose[i].position.z
n.create_subscription(ModelStates, '/gazebo/model_states', ms, 10)
pub = n.create_publisher(Twist, '/cmd_vel', 10)
t0 = time.time(); last = 0
v, w = float(sys.argv[1]), float(sys.argv[2])
while time.time() - t0 < 30:
    rclpy.spin_once(n, timeout_sec=0.05); T = time.time() - t0
    c = Twist()
    if 3 < T < 18: c.linear.x, c.angular.z = v, w
    pub.publish(c)
    if T - last > 2.5 and 'imu' in st and 'gz' in st:
        last = T
        print('%4.1fs %s IMU 기울기 %5.1f° (앞방향 %+5.1f°) | Gazebo 실제 %5.1f° (앞방향 %+5.1f°) z=%.3f'
              % (T, '달림' if 3 < T < 18 else '정지', *st['imu'], *st['gz'], st['z']), flush=True)
PY
echo "== 원 주행 v=0.2 w=0.3"; python3 $S/cmp.py 0.2 0.3
# 정리: 이 스크립트가 띄운 것만
kill -TERM $(jobs -p) 2>/dev/null; sleep 2
pkill -KILL -f "gzserver /tmp/claude-1000/s/041896248224/scratchpad/empty_state.world"; sleep 1
pgrep -a gzserver || echo 정리됨
