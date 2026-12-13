#!/bin/bash
# 레벨 4 연습 환경(lv4_env)에서 자율 주행 한 번 + 기록 남기기
#   bash lv4_run.sh [시간(초, 기본 900)] [x] [y] [yaw]
# 로봇 노드가 쓰는 것만으로 기록 (/gazebo 의 실제 위치 · 벽 정보는 쓰지 않음)
DUR=${1:-900}; X=${2:--8.0}; Y=${3:--8.0}; YAW=${4:-0.785}
RUN=~/ros2_26/lv4_runs/$(date +%Y%m%d_%H%M%S); mkdir -p $RUN
source /usr/share/gazebo/setup.sh; source /opt/ros/humble/setup.bash; source ~/turtlebot3_ws/install/setup.bash; source ~/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID_RUN:-89} GAZEBO_MASTER_URI=http://127.0.0.1:${GZ_PORT:-23463} TURTLEBOT3_MODEL=${MODEL:-burger_cam}
export FLOOR_SLAM_LOGDIR=~/.ros/floor_slam_$ROS_DOMAIN_ID; rm -rf $FLOOR_SLAM_LOGDIR
EXARGS=${EXARGS:-}   # 탐색 노드 추가 인자 (예: EXARGS='-p use_vwalls:=false')
echo "출발 ($X, $Y, yaw $YAW), 시간 $DUR 초, 기록 $RUN" | tee $RUN/info.txt
if [ -n "$WORLD" ]; then   # 직접 만든 시험 월드 (함정 · 출구 연습). 공식 월드는 안 건드림
  echo "시험 월드 $WORLD" | tee -a $RUN/info.txt
  ros2 launch gazebo_ros gzserver.launch.py world:=$WORLD > $RUN/env.log 2>&1 &
  ros2 run tb3_maze scan_degrade --ros-args -p use_sim_time:=true > $RUN/scan_degrade.log 2>&1 &
else
  ros2 launch tb3_maze lv4_env.launch.py gui:=false > $RUN/env.log 2>&1 &
fi
for i in $(seq 1 40); do ros2 service list 2>/dev/null | grep -q /spawn_entity && break; sleep 1; done
SDF=$(ros2 run tb3_maze lv4_robot --model $TURTLEBOT3_MODEL | awk '/레벨 4용 모델/{print $NF}')
ros2 run gazebo_ros spawn_entity.py -entity $TURTLEBOT3_MODEL -file $SDF -x $X -y $Y -z 0.01 -Y $YAW > $RUN/spawn.log 2>&1
if [ -n "$MOVING" ]; then   # 움직이는 벽 (JSON 을 문자열 파라미터로 넘기려고 params 파일 사용)
  python3 -c "import json,sys; print('moving_wall:\n  ros__parameters:\n    use_sim_time: true\n    walls: ' + json.dumps(open(sys.argv[1]).read().strip()))" $MOVING > $RUN/moving_params.yaml
  ros2 run tb3_maze moving_wall --ros-args --params-file $RUN/moving_params.yaml > $RUN/moving_wall.log 2>&1 &
fi
[ -n "$WORLD" ] && python3 /home/kumoh/ros2_26/lv4_tests/test_judge.py $RUN/judge.log $TURTLEBOT3_MODEL > /dev/null 2>&1 &
ros2 launch turtlebot3_gazebo robot_state_publisher.launch.py use_sim_time:=true > $RUN/rsp.log 2>&1 &
ros2 run tb3_maze floor_detector --ros-args -p use_sim_time:=true > $RUN/floor_detector.log 2>&1 &
ros2 run tb3_maze floor_slam --ros-args -p use_sim_time:=true -p team:=run -p maze:=lv4 -p out_dir:=$RUN/maps > $RUN/floor_slam.log 2>&1 &
ros2 run tb3_maze trap_detector --ros-args -p use_sim_time:=true > $RUN/trap_detector.log 2>&1 &
if [ -n "$BAG" ]; then   # 센서 기록 (SLAM 설정을 시뮬레이션 없이 다시 시험하려고)
  ros2 bag record -o $RUN/bag /scan /odom /imu /tf /tf_static /clock /floor /imu_settled > $RUN/bag.log 2>&1 &
  BAGPID=$!
fi
ros2 run tb3_maze floor_color --ros-args -p use_sim_time:=true -p save_dir:=$RUN/color > $RUN/floor_color.log 2>&1 &
${EXPLORER_CMD:-ros2 run tb3_maze lv4_explorer} --ros-args -p use_sim_time:=true $EXARGS > $RUN/explorer.log 2>&1 &
echo "도메인 $ROS_DOMAIN_ID, 포트 $GAZEBO_MASTER_URI, 탐색 인자 '$EXARGS', 탐색 노드 '${EXPLORER_CMD:-기본}'" >> $RUN/info.txt
# 30 초마다 로봇 상태 기록 (로봇 노드가 낸 정보만)
python3 - $DUR $RUN <<'PY'
import json, sys, time, rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from std_msgs.msg import String, Int32
rclpy.init(); n = Node('run_logger'); st = {}
lat = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
n.create_subscription(String, '/explorer/status', lambda m: st.__setitem__('ex', json.loads(m.data)), 10)
n.create_subscription(Int32, '/floor', lambda m: st.__setitem__('floor', m.data), lat)
n.create_subscription(String, '/traps', lambda m: st.__setitem__('traps', len(json.loads(m.data))), lat)
dur, run = float(sys.argv[1]), sys.argv[2]
import os
stop_floor = int(os.environ.get('STOP_FLOOR', '0'))   # 이 층에 닿으면 extra 초 더 보고 끝 (0 이면 끄기)
extra = float(os.environ.get('STOP_EXTRA', '120'))   # 0 이하면 목표 층에 닿아도 안 끝냄 (계속 탐색)
t0 = time.time(); last = -99; maxf = 1; reached = None
# ---- 감시: 이상한 주행이면 바로 끝냄 (0 이면 끔) ----
W_STALL = float(os.environ.get('WATCH_STALL', '900'))       # 최고 층이 이 시간(s) 동안 안 바뀜
W_SAME = float(os.environ.get('WATCH_SAME', '180'))         # FOLLOW · CORNER · TURN 말고 한 상태가 이 시간 계속
W_REPEAT = int(os.environ.get('WATCH_REPEAT', '6'))         # 2분 안에 물러나기 또는 막힘이 이만큼
W_AWAY = float(os.environ.get('WATCH_AWAY', '6'))           # 마지막으로 벽 본 곳에서 이만큼(m) 멀어짐
W_FLOOR = os.environ.get('WATCH_FLOOR', '1') == '1'         # 층이 1 보다 작아짐
maxf_t = time.time(); same_state = None; same_t = time.time(); rep_hist = []; stop_reason = None
def watch(st, now):
    global maxf_t, same_state, same_t, rep_hist
    ex = st.get('ex', {}); f = st.get('floor', 1)
    if ex.get('state') == 'DONE':
        if ex.get('escape_t') is not None:   # 위층에서 미로 밖으로 나옴
            return '★ 탈출 추정: %s층 미로 밖으로 나옴 — 실제 %.0f 초 (sim %.1f 초)' % (f, now - t0, ex['escape_t'])
        if ex.get('green_t') is not None:
            return '★ 초록(출구) 도착 (출구 막힘) — 실제 %.0f 초 (sim %.1f 초) [제출 기록]' % (now - t0, ex['green_t'])
        return '초록(출구) 도착 — DONE'
    try:
        tl = float(ex.get('tilt_deg') or 0)
    except (TypeError, ValueError):
        tl = 0.0
    if tl > 60:      # 넘어짐: 기울기 60° 넘게 20 초 (235851: 옆으로 누운 채 바퀴만 3 분 돎)
        globals()['tip_t'] = globals().get('tip_t') or now
        if now - globals()['tip_t'] > 20:
            return '넘어짐 — 기울기 %.0f° 가 20 초 넘게' % tl
    else:
        globals()['tip_t'] = None
    if W_FLOOR and f < 1:
        return '층이 %d — 출발층 아래로 떨어짐/내려감' % f
    if W_STALL and now - maxf_t > W_STALL and not (stop_floor and maxf >= stop_floor) \
            and ex.get('state') not in ('RAMP', 'SETTLE', 'CALM'):   # 꼭대기 층에선 끔. 경사로 오르는 중엔 기다림 (173852: 오르던 중 900 s 에 끊김, 915 s 에 2층)
        return '최고 층 %d 이 %.0f 분째 그대로 — 정체' % (maxf, (now - maxf_t) / 60)
    s_ = ex.get('state')
    if s_ != same_state:
        same_state, same_t = s_, now
    elif W_SAME and s_ not in ('FOLLOW', 'CORNER', 'TURN', 'EXPLORE', None) and now - same_t > W_SAME:
        return '%s 상태가 %.0f 초째 — 멈춤/헛돎' % (s_, now - same_t)
    cnt = (ex.get('n_backoff') or 0) + (ex.get('n_stuck') or 0)
    rep_hist.append((now, cnt)); rep_hist = [(t, c) for t, c in rep_hist if now - t <= 120]
    top = stop_floor and maxf >= stop_floor          # 꼭대기 층: 더 오래 돌아다니게 반복 물러나기 기준 2배
    if W_REPEAT and rep_hist and cnt - rep_hist[0][1] >= W_REPEAT * (2 if top else 1):
        return '2분 안에 물러나기/막힘 %d 번 — 같은 곳에서 버팀' % (cnt - rep_hist[0][1])
    if W_AWAY and (ex.get('away') or 0) > W_AWAY:
        return '마지막 벽에서 %.1f m 멀어짐 — 미로 밖으로 이탈' % ex.get('away')
    return None
with open(run + '/timeline.txt', 'w') as f:
    # 처음 15 초: 같은 도메인에서 막 끝난 이전 판 노드의 남은(latched) 메시지가 섞일 수 있음 → 받은 값 버림
    # (16:58 판: 시작 0 초에 이전 판의 '3층 · 물러나기 13번' 을 받아 1 초 만에 감시 종료)
    while time.time() - t0 < 15:
        rclpy.spin_once(n, timeout_sec=0.2)
    st.clear(); maxf_t = time.time(); same_t = time.time(); rep_hist = []
    while time.time() - t0 < dur:
        rclpy.spin_once(n, timeout_sec=0.2)
        f_now = st.get('floor', 1)
        if f_now > maxf:
            simt_ = st.get('ex', {}).get('sim_t')
            msg = 'sim %s s | 실제 %4.0fs | ★ %d층 처음 도착' % ('%.1f' % simt_ if simt_ is not None else '?', time.time() - t0, f_now)
            if stop_floor and f_now >= stop_floor and extra <= 0:
                msg += ' — 시간 제한 없이 이 층 계속 탐색'
            print(msg, flush=True); f.write(msg + '\n'); f.flush()
        if f_now > maxf:
            maxf_t = time.time()
        maxf = max(maxf, f_now)
        gt = st.get('ex', {}).get('green_t')
        if gt is not None and not globals().get('green_logged'):
            green_logged = True
            msg = 'sim %.1f s | 실제 %4.0fs | ★ 초록(출구) 도착 %s층 — sim %.1f 초 [제출 기록]' % (gt, time.time() - t0, st.get('floor'), gt)
            print(msg, flush=True); f.write(msg + '\n'); f.flush()
        stop_reason = watch(st, time.time())
        if stop_reason:
            msg = '실제 %4.0fs | ■ 감시로 종료: %s' % (time.time() - t0, stop_reason)
            print(msg, flush=True); f.write(msg + '\n'); f.flush()
            open(run + '/stop_reason.txt', 'w').write(stop_reason + '\n')
            break
        if stop_floor and maxf >= stop_floor and reached is None:
            reached = time.time()
        if reached and extra > 0 and time.time() - reached > extra:
            msg = '목표 %d층 도착 후 %.0f 초 → 종료' % (stop_floor, extra)
            print(msg, flush=True); f.write(msg + '\n'); break
        if time.time() - last >= 30:
            last = time.time()
            ex = st.get('ex', {})
            simt = n.get_clock().now().nanoseconds * 1e-9
            line = 'sim %s s | 실제 %4.0fs | 층 %s (최고 %d) | 상태 %s | %s손 | 기울기 %s° | 가상벽 %s | 이 층 반복 %s | 함정 %s | 빨강 %s | 초록 %s | 둘러봄 %s | target %s' % (
                ex.get('sim_t'), time.time() - t0, st.get('floor'), maxf, ex.get('state'), {'right': '오른', 'left': '왼'}.get(ex.get('hand'), '?'),
                ex.get('tilt_deg'), ex.get('vwalls'), ex.get('floor_loops'), st.get('traps', 0), ex.get('red'), ex.get('goal'), ex.get('looks'), ex.get('params', {}).get('target_dist'))
            print(line, flush=True); f.write(line + '\n'); f.flush()
PY
# 정리: 이 도메인(ROS_DOMAIN_ID)으로 띄운 프로세스만 (동시에 도는 다른 시험은 안 건드림)
mine() { for p in $(pgrep -f "$1"); do tr '\0' '\n' < /proc/$p/environ 2>/dev/null | grep -qx "ROS_DOMAIN_ID=$ROS_DOMAIN_ID" && echo $p; done; }
kill -TERM $(mine "lv4_explorer.*--ros-args") $(mine "lib/tb3_maze/floor_slam") 2>/dev/null; sleep 6
[ -n "$BAGPID" ] && { pkill -INT -P $BAGPID; kill -INT $BAGPID; sleep 3; }
cp -r $FLOOR_SLAM_LOGDIR $RUN/cartographer_logs 2>/dev/null
kill -TERM $(jobs -p) 2>/dev/null; sleep 2
kill -TERM $(mine "lib/tb3_maze/") $(mine "__node:=robot_state_publisher") $(mine "cartographer") 2>/dev/null
kill -KILL $(mine "gzserver") 2>/dev/null; kill $(mine "test_judge.py") 2>/dev/null; sleep 1
L=$(mine "gzserver|lib/tb3_maze|robot_state_publisher|cartographer"); [ -z "$L" ] && echo 정리됨 || ps -o pid,args -p $L
echo "기록: $RUN"; ls $RUN $RUN/maps 2>/dev/null
