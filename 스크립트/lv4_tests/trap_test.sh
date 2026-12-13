#!/bin/bash
# 직접 만든 경사로 월드에서 trap_detector + floor_detector + floor_slam 시험. 이 스크립트가 심판 역할로 순간이동시킴
S=/tmp/claude-1000/s/041896248224/scratchpad; cd $S
source /usr/share/gazebo/setup.sh; source /opt/ros/humble/setup.bash; source ~/turtlebot3_ws/install/setup.bash; source ~/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=89 GAZEBO_MASTER_URI=http://127.0.0.1:23461 TURTLEBOT3_MODEL=burger
rm -rf $S/out4 ~/.ros/floor_slam
ros2 launch gazebo_ros gzserver.launch.py world:=$S/ramp_test.world > $S/t_env.log 2>&1 &
ros2 run tb3_maze scan_degrade --ros-args -p use_sim_time:=true > $S/t_sd.log 2>&1 &
for i in $(seq 1 40); do ros2 service list 2>/dev/null | grep -q /spawn_entity && break; sleep 1; done
ros2 run gazebo_ros spawn_entity.py -entity burger -file $S/robot/turtlebot3_burger_lv4.sdf -x 0 -y 0 -z 0.01 -Y 0 2>&1 | tail -1
ros2 launch turtlebot3_gazebo robot_state_publisher.launch.py use_sim_time:=true > $S/t_rsp.log 2>&1 &
ros2 run tb3_maze floor_detector --ros-args -p use_sim_time:=true > $S/t_fd.log 2>&1 &
ros2 run tb3_maze floor_slam --ros-args -p use_sim_time:=true -p team:=test -p maze:=trap -p out_dir:=$S/out4 -p save_period:=3.0 > $S/t_fs.log 2>&1 &
ros2 run tb3_maze trap_detector --ros-args -p use_sim_time:=true > $S/t_td.log 2>&1 &
sleep 6
python3 - <<'PY'
import json, math, time, rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import String, Bool
from gazebo_msgs.srv import SetEntityState
rclpy.init(); n = Node('test_judge'); st = {'settled': True, 'status': {}, 'events': []}
n.create_subscription(Bool, '/imu_settled', lambda m: st.__setitem__('settled', m.data), 10)
n.create_subscription(String, '/floor_status', lambda m: st.__setitem__('status', json.loads(m.data)), 10)
n.create_subscription(String, '/trap_event', lambda m: st['events'].append(json.loads(m.data)), 10)
pub = n.create_publisher(Twist, '/cmd_vel', 10)
cli = n.create_client(SetEntityState, '/gazebo/set_entity_state'); cli.wait_for_service(timeout_sec=10)
def drive(v, w, sec):
    t0 = time.time()
    while time.time() - t0 < sec:
        c = Twist(); c.linear.x, c.angular.z = float(v), float(w); pub.publish(c); rclpy.spin_once(n, timeout_sec=0.05)
def teleport(x, y, yaw):              # 심판과 같은 방식: 멈춤 명령 + 0.6 초 동안 몇 번 옮김
    for _ in range(4):
        r = SetEntityState.Request(); r.state.name = 'burger'; r.state.reference_frame = 'world'
        r.state.pose.position.x, r.state.pose.position.y, r.state.pose.position.z = float(x), float(y), 0.01
        r.state.pose.orientation.z, r.state.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        cli.call_async(r); drive(0, 0, 0.15)
def log(tag):
    s = st['status']; print('%-26s 층 %s, settled %s, 함정 이벤트 %d 건' % (tag, s.get('floor'), st['settled'], len(st['events'])), flush=True)
def wait_settled(limit=45):
    t0 = time.time()
    while not st['settled'] and time.time() - t0 < limit: drive(0, 0, 0.2)
    return time.time() - t0
drive(0, 0, 4); log('출발 (기준 스캔 모으는 중)')
drive(0, 0.8, 8); drive(0.15, 0.4, 5); drive(-0.15, -0.4, 5); drive(0, 0, 1); log('1층 정상 주행 후 (오탐 확인)')
drive(0, 0.8, 1.5)                                                     # 대충 +x 로 되돌리기 위해 아래에서 정렬
teleport(0, 0, 0); drive(0, 0, 3); n0 = len(st['events']); log('정렬용으로 출발점에 다시 둠')
st['events'].clear()
t0 = time.time()
while time.time() - t0 < 17: drive(0.2, 0, 0.1)
drive(0, 0, 0.5); print('  settled 까지 %.1f 초' % wait_settled(), flush=True); log('경사로 오른 뒤')
drive(0, 0, 3); drive(0, 0.8, 8); drive(0.1, 0.0, 3); drive(0, 0, 4); log('2층 주행 후 (오탐 확인)')
teleport(0, 0, 0); drive(0, 0, 2); log('★ 2층에서 출발점으로 순간이동')
print('  settled 까지 %.1f 초' % wait_settled(), flush=True); drive(0, 0, 5); log('함정 처리 후')
drive(0, 0.8, 4); drive(0, 0, 2)
teleport(0.0, -0.9, 1.0); drive(0, 0, 3); log('★ 출발점이 아닌 곳으로 순간이동')
print('함정 이벤트:', json.dumps(st['events'], ensure_ascii=False), flush=True)
PY
sleep 3
echo "--- trap_detector"; cat $S/t_td.log; echo "--- floor_detector"; cat $S/t_fd.log; echo "--- floor_slam"; cat $S/t_fs.log; echo "--- 파일"; ls $S/out4
# 정리
pkill -TERM -f "lib/tb3_maze/floor_slam"; sleep 6
kill -TERM $(jobs -p) 2>/dev/null; sleep 2
pkill -TERM -f "lib/tb3_maze/(floor_detector|scan_degrade|trap_detector)"; pkill -TERM -f "__node:=robot_state_publisher"
pkill -KILL -f "gzserver .*ramp_test.world"; sleep 1
pgrep -af "gzserver|lib/tb3_maze|robot_state_publisher|cartographer" || echo 정리됨
