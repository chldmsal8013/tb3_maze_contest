#!/bin/bash
# 직접 만든 경사로 시험 월드에서 lv4 로봇 + scan_degrade + floor_detector + floor_slam
S=/tmp/claude-1000/s/041896248224/scratchpad; cd $S
source /usr/share/gazebo/setup.sh; source /opt/ros/humble/setup.bash; source ~/turtlebot3_ws/install/setup.bash; source $S/ws/install/setup.bash
export ROS_DOMAIN_ID=89 GAZEBO_MASTER_URI=http://127.0.0.1:23460 TURTLEBOT3_MODEL=burger
rm -rf $S/out3 ~/.ros/floor_slam
ros2 launch gazebo_ros gzserver.launch.py world:=$S/ramp_test.world > $S/r_env.log 2>&1 &
ros2 run tb3_maze scan_degrade --ros-args -p use_sim_time:=true > $S/r_sd.log 2>&1 &
for i in $(seq 1 40); do ros2 service list 2>/dev/null | grep -q /spawn_entity && break; sleep 1; done
ros2 run gazebo_ros spawn_entity.py -entity burger -file $S/robot/turtlebot3_burger_lv4.sdf -x 0 -y 0 -z 0.01 -Y 0 2>&1 | tail -1
ros2 launch turtlebot3_gazebo robot_state_publisher.launch.py use_sim_time:=true > $S/r_rsp.log 2>&1 &
ros2 run tb3_maze floor_detector --ros-args -p use_sim_time:=true > $S/r_fd.log 2>&1 &
ros2 run tb3_maze floor_slam --ros-args -p use_sim_time:=true -p team:=test -p maze:=ramp -p out_dir:=$S/out3 -p save_period:=3.0 > $S/r_fs.log 2>&1 &
sleep 6
python3 - <<'PY'
# 1층에서 한 바퀴 둘러보기 → 직진으로 경사로 오르기 → 꼭대기에서 settled 기다리기 → 2층에서 둘러보기
import json, time, rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import String, Bool
rclpy.init(); n = Node('ramp_driver'); st = {'settled': True, 'status': {}}
n.create_subscription(Bool, '/imu_settled', lambda m: st.__setitem__('settled', m.data), 10)
n.create_subscription(String, '/floor_status', lambda m: st.__setitem__('status', json.loads(m.data)), 10)
pub = n.create_publisher(Twist, '/cmd_vel', 10)
def drive(v, w, sec):
    t0 = time.time()
    while time.time() - t0 < sec:
        c = Twist(); c.linear.x, c.angular.z = float(v), float(w); pub.publish(c); rclpy.spin_once(n, timeout_sec=0.05)
def log(tag):
    s = st['status']; print('%-22s 층 %s, 상태 %s, 기울기 %s°, settled %s' % (tag, s.get('floor'), s.get('state'), s.get('tilt_deg'), st['settled']), flush=True)
drive(0, 0, 1); log('출발')
drive(0, 0.8, 8); drive(0, 0, 1); log('1층 제자리 한 바퀴 후')   # 약 360°
t0 = time.time(); peak = 0
while time.time() - t0 < 17:                                      # 0.2 m/s × 17 s ≈ 3.4 m → 꼭대기 넘어 단상 위
    drive(0.2, 0, 0.1); peak = max(peak, st['status'].get('tilt_deg', 0))
drive(0, 0, 0.5); log('경사로 오른 직후'); print('  경사로에서 최대 기울기 %.1f°' % peak, flush=True)
t0 = time.time()
while not st['settled'] and time.time() - t0 < 40:
    drive(0, 0, 0.2)
print('  settled 까지 %.1f 초' % (time.time() - t0), flush=True); log('흔들림 가라앉은 뒤')
drive(0, 0, 3)                                                    # SLAM 다시 켜질 시간
drive(0, 0.8, 8); drive(0, 0, 4); log('2층 제자리 한 바퀴 후')
PY
sleep 4
echo "--- detector"; cat $S/r_fd.log; echo "--- floor_slam"; cat $S/r_fs.log; echo "--- 파일"; ls $S/out3
# 정리
pkill -TERM -f "lib/tb3_maze/floor_slam"; sleep 6
kill -TERM $(jobs -p) 2>/dev/null; sleep 2
pkill -TERM -f "lib/tb3_maze/(floor_detector|scan_degrade)"; pkill -TERM -f "__node:=robot_state_publisher"
pkill -KILL -f "gzserver .*ramp_test.world"; sleep 1
pgrep -af "gzserver|lib/tb3_maze|robot_state_publisher|cartographer" || echo 정리됨
