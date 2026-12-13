"""레벨 4: 층별 SLAM 지도 만들기 · 저장 (floor_detector 의 /floor, /imu_settled 를 받아 씀)

    ros2 run tb3_maze floor_detector --ros-args -p use_sim_time:=true
    ros2 run tb3_maze floor_slam --ros-args -p use_sim_time:=true -p team:=3팀 -p maze:=tower

하는 일
  - 층마다 cartographer 를 새로 켬 (/odom 높이가 늘 0 이라, 한 지도에 그리면 층들이 겹침)
      층이 바뀌면 → cartographer 끔 → 흔들림이 가라앉으면(/imu_settled) → 새 층용으로 다시 켬
  - 평지에서 잠잠할 때(settled)의 /map 만 '좋은 지도'로 기억하고 save_period 초마다 저장
      → 경사로에 올라 기울거나 흔들리기 시작하면 저장을 멈추므로, 경사로 직전의 깨끗한 지도가 남음
  - 저장: <out_dir>/<team>_<maze>_<N>층.pgm/.yaml  (save_map 과 같은 형식, Nav2 에서 그대로 읽힘)
      같은 층에 다시 오면(함정 등) 방문마다 _<N>층_방문<k> 로도 저장하고,
      <N>층 파일은 그 층에서 가장 넓게(알아낸 칸이 많게) 그린 지도로 유지
  - Ctrl+C 로 끄면 마지막 좋은 지도를 저장하고 cartographer 도 끔

발행  /floor_slam/status  std_msgs/String (JSON)
서비스 ~/save_now  std_srvs/Trigger  (지금 바로 저장)
"""
import json
from collections import deque
import math
import os
import signal
import subprocess
import time

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import Bool, Int32, String
from std_srvs.srv import Trigger


def known_cells(msg):
    """빈 곳(0~25) + 벽(65~100) 칸 수"""
    return sum(1 for v in msg.data if 0 <= v <= 25 or v >= 65)


def write_map(msg, path_no_ext):
    """OccupancyGrid → pgm + yaml (map_saver 와 같은 trinary 형식). 알아낸 칸 수(빈 곳 + 벽)를 돌려줌"""
    w, h, res = msg.info.width, msg.info.height, msg.info.resolution
    data = msg.data
    known = 0
    rows = []
    for y in range(h - 1, -1, -1):                     # 이미지는 위쪽 행부터, 지도는 아래쪽 행부터
        base = y * w
        row = bytearray(w)
        for x in range(w):
            v = data[base + x]
            if v < 0:
                row[x] = 205
            elif v >= 65:
                row[x] = 0
                known += 1
            elif v <= 25:
                row[x] = 254
                known += 1
            else:
                row[x] = 205
        rows.append(bytes(row))
    name = os.path.basename(path_no_ext)
    tmp = path_no_ext + '.tmp'
    with open(tmp, 'wb') as f:                          # 쓰는 도중에 꺼져도 이전 파일이 깨지지 않게 임시 파일 → 이름 바꾸기
        f.write(b'P5\n# tb3_maze floor_slam\n%d %d\n255\n' % (w, h))
        f.writelines(rows)
    os.replace(tmp, path_no_ext + '.pgm')
    o = msg.info.origin
    q = o.orientation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    with open(tmp, 'w') as f:
        f.write('image: %s.pgm\nmode: trinary\nresolution: %.3f\norigin: [%.3f, %.3f, %.3f]\n'
                'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n'
                % (name, res, o.position.x, o.position.y, yaw))
    os.replace(tmp, path_no_ext + '.yaml')
    return known


def _child_signals():
    """이 노드가 SIGINT 무시 상태로 켜졌어도(백그라운드 실행 등) cartographer 는 Ctrl+C 로 꺼지게"""
    signal.signal(signal.SIGINT, signal.SIG_DFL)
    signal.signal(signal.SIGTERM, signal.SIG_DFL)


def _raise_interrupt(signum, frame):
    raise KeyboardInterrupt


class FloorSlam(Node):

    def __init__(self):
        super().__init__('floor_slam')
        P = self.declare_parameter
        P('team', os.environ.get('ROS_DOMAIN_ID', 'team'))
        P('maze', 'lv4')
        P('out_dir', '~/maze_submit')
        P('config_dir', '')                     # 비우면 <tb3_maze share>/slam
        P('config_basename', 'floor_slam_2d.lua')
        P('resolution', 0.05)
        P('save_period', 5.0)                   # 좋은 지도를 이 주기(초)로 저장
        P('start_delay', 1.0)                   # settled 가 된 뒤 이만큼 더 기다렸다 SLAM 시작 (초)
        P('floor_wait', 3.0)                    # /floor 가 이 시간 안에 안 오면 1층으로 보고 시작
        P('stop_timeout', 5.0)                  # cartographer 가 이 안에 안 꺼지면 강제 종료
        P('trap_hold', 2.5)                     # 함정 뒤 이 시간 동안은 SLAM 을 다시 켜지 않음 (심판이 로봇을 다시 맞추는 중)
        g = lambda n: self.get_parameter(n).value
        self.out = os.path.expanduser(g('out_dir'))
        os.makedirs(self.out, exist_ok=True)
        self.cfg_dir = g('config_dir') or os.path.join(get_package_share_directory('tb3_maze'), 'slam')
        self.sim_time = self.get_parameter('use_sim_time').value

        self.floor = None
        self.born = time.time()
        self.settled = False
        self.settled_since = None
        self.procs = []                 # 지금 돌고 있는 cartographer 프로세스들
        self.run_floor = None           # 지금 SLAM 중인 층
        self.run_start = None           # 그 SLAM 을 켠 시각 (이보다 오래된 /map 은 버림)
        self.stopping = None            # (프로세스들, 강제 종료 시각)
        self.good = None                # 지금 층의 마지막 '좋은 지도'
        self.good_saved = True
        self.last_save = 0.0
        self.visits = {}                # 층 → 방문 횟수
        self.best = {}                  # 층 → 가장 넓게 그린 지도의 알아낸 칸 수
        self.saved = []                 # 저장 기록
        self.recent = deque(maxlen=8)   # 최근 좋은 지도들 (시각, 지도) — 함정 때 튀기 전 지도로 되돌리기
        self.hold_until = 0.0           # 이 시각 전에는 SLAM 을 켜지 않음

        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.VOLATILE)
        self.create_subscription(Int32, '/floor', self.on_floor, latched)
        self.create_subscription(Bool, '/imu_settled', self.on_settled, 10)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, map_qos)
        self.create_subscription(String, '/trap_event', self.on_trap, 10)
        self.status_pub = self.create_publisher(String, '/floor_slam/status', 10)
        self.create_service(Trigger, '~/save_now', self.on_save_now)
        self.create_timer(0.5, self.tick)
        self.get_logger().info('층별 SLAM 준비. 저장 위치 %s, 설정 %s/%s'
                               % (self.out, self.cfg_dir, g('config_basename')))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # ---------------- 입력 ----------------
    def on_floor(self, msg):
        if msg.data != self.floor:
            self.get_logger().info('층: %s → %d' % (self.floor, msg.data))
        self.floor = msg.data

    def on_settled(self, msg):
        if msg.data and not self.settled:
            self.settled_since = self.now()
        self.settled = msg.data

    def on_map(self, msg):
        if self.procs and self.floor == self.run_floor:
            st_ = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            if not (st_ and self.run_start and st_ < self.run_start):
                self.map_seen = True                   # 이번 cartographer 가 지도를 내고 있음 (멈춤 감시용)
        if not self.procs or self.floor != self.run_floor or not self.settled:
            return                                     # 기울거나 흔들리는 중 / 층이 바뀌는 중의 지도는 안 씀
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if stamp and self.run_start and stamp < self.run_start:
            return                                     # 이전 cartographer 가 남긴 지도
        self.good = msg
        self.good_saved = False
        self.recent.append((stamp, msg))

    def on_trap(self, msg):
        """trap_detector: 순간이동됨 → 튀기 전 지도로 되돌리고, 그 층 SLAM 을 끔 (층이 같아도 지도가 끊겼으므로)"""
        ev = json.loads(msg.data)
        tb = ev.get('t_before', 0.0)
        before = [m for st, m in self.recent if st <= tb]
        self.good = before[-1] if before else None
        self.good_saved = self.good is None
        self.recent.clear()
        self.hold_until = self.now() + self.get_parameter('trap_hold').value
        self.get_logger().warn('함정 알림: %s층 지도를 튀기 전(%.1f s) 것으로 되돌림%s'
                               % (ev.get('floor'), tb, '' if before else ' — 되돌릴 지도 없음'))
        if self.procs:
            self.stop_slam('함정으로 순간이동')

    # ---------------- cartographer 켜고 끄기 ----------------
    def start_slam(self, floor):
        self.visits[floor] = self.visits.get(floor, 0) + 1
        v = self.visits[floor]
        logdir = os.path.expanduser(os.environ.get('FLOOR_SLAM_LOGDIR', '~/.ros/floor_slam'))
        os.makedirs(logdir, exist_ok=True)
        sim = ['--ros-args', '-p', 'use_sim_time:=%s' % ('true' if self.sim_time else 'false')]
        cmds = [
            ['ros2', 'run', 'cartographer_ros', 'cartographer_node',
             '-configuration_directory', self.cfg_dir,
             '-configuration_basename', self.get_parameter('config_basename').value] + sim,
            ['ros2', 'run', 'cartographer_ros', 'cartographer_occupancy_grid_node',
             '-resolution', str(self.get_parameter('resolution').value), '-publish_period_sec', '1.0'] + sim,
        ]
        self.procs = []
        for i, c in enumerate(cmds):
            log = open(os.path.join(logdir, '%d층_방문%d_%s.log' % (floor, v, ('slam', 'grid')[i])), 'w')
            self.procs.append(subprocess.Popen(c, stdout=log, stderr=subprocess.STDOUT,
                                               start_new_session=True, preexec_fn=_child_signals))
        self.run_floor = floor
        self.run_start = self.now()
        self.map_seen = False
        self.good = None
        self.good_saved = True
        self.recent.clear()
        self.last_save = self.now()
        self.get_logger().info('%d층 SLAM 시작 (방문 %d번째, 로그 %s)' % (floor, v, logdir))

    def stop_slam(self, reason):
        self.save_good('끄기 전')
        for p in self.procs:
            try:
                os.killpg(p.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
        self.stopping = (self.procs, time.time() + self.get_parameter('stop_timeout').value)
        self.get_logger().info('%s층 SLAM 끔 (%s)' % (self.run_floor, reason))
        self.procs = []
        self.run_floor = None

    def reap(self):
        """끄라고 한 cartographer 가 다 꺼졌는지 확인, 너무 오래 걸리면 강제 종료"""
        procs, deadline = self.stopping
        alive = [p for p in procs if p.poll() is None]
        if alive and time.time() > deadline:
            for p in alive:
                try:
                    os.killpg(p.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
            self.get_logger().warn('cartographer 가 늦게 꺼져 강제 종료했습니다')
            alive = []
        if not alive:
            self.stopping = None

    # ---------------- 저장 ----------------
    def save_good(self, why):
        if self.good is None or self.good_saved or self.run_floor is None:
            return None
        if known_cells(self.good) == 0:
            return None                                # 아직 아무것도 안 그려진 지도
        f, v = self.run_floor, self.visits.get(self.run_floor, 1)
        base = '%s_%s_%d층' % (self.get_parameter('team').value, self.get_parameter('maze').value, f)
        known = write_map(self.good, os.path.join(self.out, '%s_방문%d' % (base, v))) if v > 1 else None
        best = self.best.get(f, -1)
        main = False
        if v == 1 or known is None or known >= best:
            known = write_map(self.good, os.path.join(self.out, base))
            self.best[f] = known
            main = True
        self.good_saved = True
        self.last_save = self.now()
        res = self.good.info.resolution
        rec = {'floor': f, 'visit': v, 'why': why, 'known_m2': round(known * res * res, 2), 'main': main}
        self.saved.append(rec)
        self.get_logger().info('%d층 지도 저장 (%s): 알아낸 넓이 %.1f m²%s'
                               % (f, why, rec['known_m2'], '' if main else ' — 이전 방문 지도가 더 넓어 방문별 파일에만 저장'))
        return rec

    def on_save_now(self, request, response):
        self.good_saved = False if self.good is not None else True
        rec = self.save_good('수동')
        response.success = rec is not None
        response.message = json.dumps(rec, ensure_ascii=False) if rec else '저장할 지도가 아직 없습니다'
        return response

    # ---------------- 주기 처리 ----------------
    def tick(self):
        if self.stopping:
            self.reap()
        if self.floor is None:
            if time.time() - self.born > self.get_parameter('floor_wait').value:
                self.get_logger().warn('/floor 가 안 들어와 1층으로 보고 시작합니다 (floor_detector 를 켜 주세요)')
                self.floor = 1
            else:
                return
        if self.procs:
            dead = [p for p in self.procs if p.poll() is not None]
            if dead:
                self.get_logger().error('cartographer 가 꺼졌습니다 (~/.ros/floor_slam 로그 확인). 다시 켭니다')
                self.stop_slam('비정상 종료')
            elif self.floor != self.run_floor:
                self.stop_slam('층 변화 %d → %d' % (self.run_floor, self.floor))
            elif not getattr(self, 'map_seen', True) and self.now() - self.run_start > 25.0:
                # cartographer 가 켜졌는데 지도를 하나도 안 냄 (205806 5층: 'Added trajectory' 뒤 아무 기록 없이 15 분 → 탐색 · 초록 위치 모두 멈춤)
                self.get_logger().error('%d층 cartographer 가 25 초 동안 지도를 안 냄 → 껐다 다시 켬' % self.run_floor)
                self.stop_slam('지도 안 나옴')
            elif self.settled and not self.good_saved and \
                    self.now() - self.last_save >= self.get_parameter('save_period').value:
                self.save_good('주기')
        elif not self.stopping and self.settled and self.settled_since is not None and \
                self.now() >= self.hold_until and \
                self.now() - self.settled_since >= self.get_parameter('start_delay').value:
            self.start_slam(self.floor)
        self.status_pub.publish(String(data=json.dumps({
            'floor': self.floor, 'slam_floor': self.run_floor, 'settled': self.settled,
            'have_map': self.good is not None, 'visits': self.visits, 'saved': self.saved[-5:]},
            ensure_ascii=False)))

    def shutdown(self):
        if self.procs:
            self.stop_slam('노드 종료')
        if self.stopping:
            procs, _ = self.stopping
            for p in procs:
                try:
                    p.wait(timeout=self.get_parameter('stop_timeout').value)
                except subprocess.TimeoutExpired:
                    os.killpg(p.pid, signal.SIGKILL)


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, _raise_interrupt)      # 무시 상태로 켜졌어도 Ctrl+C 를 받게
    signal.signal(signal.SIGTERM, _raise_interrupt)     # launch · kill 로 끌 때도 저장하고 cartographer 정리
    node = FloorSlam()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
