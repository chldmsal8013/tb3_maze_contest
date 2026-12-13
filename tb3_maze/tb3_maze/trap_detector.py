"""레벨 4: 함정(출발점으로 순간이동) 감지 노드 — 알림이 없으므로 LiDAR 로 알아냄

    ros2 run tb3_maze trap_detector --ros-args -p use_sim_time:=true

원리 (/scan, /odom, /imu_settled, /floor 만 씀)
  1) 출발 기준 스캔: 시작할 때 로봇이 멈춰 있는 동안 스캔 몇 장을 모아 '출발점 모양'으로 기억
     (함정은 늘 처음 출발 자세로 되돌리므로, 순간이동 뒤 스캔은 이것과 거의 같음)
  2) 끊김 감지: 바로 앞 스캔을 odom 이동량만큼 옮겨 지금 스캔과 겹쳐 봄
     바퀴 odom 은 순간이동을 모르니, 겹치는 비율이 갑자기 크게 떨어지면 '위치가 튐'
  3) 확인: 튄 직후 스캔이 출발 기준 스캔과 잘 맞으면 → 함정
     (튀었는데 출발점과 안 맞으면 함정으로 보지 않고 경고만)
  4) 함정이면
     - 튀기 직전 위치(map 좌표, 없으면 odom)를 함정 위치로 기록 → /trap_event, /traps
     - /floor_reset 에 start_floor(1) 발행 → floor_detector 가 층을 1로 되돌림
     - floor_slam 은 /trap_event 를 받아 튄 뒤의 망가진 지도를 버리고 SLAM 을 다시 켬
  경사로 · 흔들림 중(/imu_settled 가 False)에는 스캔이 원래 어긋나므로 판정하지 않음

발행  /trap_event  std_msgs/String (JSON, 함정 1건)
      /traps       std_msgs/String (JSON, 지금까지 함정 목록, transient_local)
      /floor_reset std_msgs/Int32
서비스 ~/capture_start  std_srvs/Trigger  (지금 자리를 출발 기준 스캔으로 다시 잡기)
"""
import json
import math
from collections import deque

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Int32, String
from std_srvs.srv import Trigger
import tf2_ros

CELL = 0.05      # 겹침 검사 격자 (m)
HALF = 4.0       # 격자 반경 (m), LiDAR 최대 거리보다 조금 크게


# ---------------- ROS 와 무관한 계산 (가짜 데이터로 시험 가능) ----------------
def scan_points(ranges, angle_min, angle_inc, rmin, rmax):
    """LaserScan 값 → 로봇(LiDAR) 기준 점들 (N x 2). inf · nan · 범위 밖은 버림"""
    r = np.asarray(ranges, dtype=float)
    a = angle_min + angle_inc * np.arange(len(r))
    ok = np.isfinite(r) & (r >= rmin) & (r < rmax * 0.99)
    return np.stack([r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])], axis=1)


def transform(pts, dx, dy, dth):
    c, s = math.cos(dth), math.sin(dth)
    return np.stack([c * pts[:, 0] - s * pts[:, 1] + dx, s * pts[:, 0] + c * pts[:, 1] + dy], axis=1)


class Grid:
    """점들을 격자에 찍고 tol 만큼 넓혀 둠 → 다른 점들이 얼마나 겹치는지 빨리 셈"""

    def __init__(self, pts, tol):
        n = int(2 * HALF / CELL) + 1
        g = np.zeros((n, n), dtype=bool)
        idx = np.floor((pts + HALF) / CELL).astype(int)
        idx = idx[(idx >= 0).all(axis=1) & (idx < n).all(axis=1)]
        g[idx[:, 0], idx[:, 1]] = True
        k = max(1, int(round(tol / CELL)))
        out = g.copy()
        for dx in range(-k, k + 1):              # 정사각형으로 넓히기
            for dy in range(-k, k + 1):
                if dx * dx + dy * dy > k * k + k:
                    continue
                out |= np.roll(np.roll(g, dx, axis=0), dy, axis=1)
        self.g, self.n = out, n

    def overlap(self, pts):
        if len(pts) == 0:
            return 0.0
        idx = np.floor((pts + HALF) / CELL).astype(int)
        ok = (idx >= 0).all(axis=1) & (idx < self.n).all(axis=1)
        hit = np.zeros(len(pts), dtype=bool)
        hit[ok] = self.g[idx[ok, 0], idx[ok, 1]]
        return float(hit.mean())


def consistency(prev_pts, cur_pts, dx, dy, dth, tol=0.10):
    """앞 스캔 기준으로 로봇이 (dx, dy, dth) 움직였다고 할 때, 지금 스캔이 앞 스캔과 겹치는 비율 0~1"""
    return Grid(prev_pts, tol).overlap(transform(cur_pts, dx, dy, dth))


def best_match(ref_grid, cur_pts, xy=0.10, xy_step=0.05, th_deg=8.0, th_step_deg=2.0):
    """출발 기준 스캔과 지금 스캔을 작은 범위(±xy m, ±th_deg°)에서 맞춰 보고 가장 잘 겹치는 비율"""
    best = 0.0
    xs = np.arange(-xy, xy + 1e-9, xy_step)
    ths = np.radians(np.arange(-th_deg, th_deg + 1e-9, th_step_deg))
    for th in ths:
        rot = transform(cur_pts, 0.0, 0.0, th)
        for dx in xs:
            for dy in xs:
                best = max(best, ref_grid.overlap(rot + (dx, dy)))
    return best


def relative(p0, p1):
    """odom 자세 p0 → p1 이동을 p0 기준 좌표로 (dx, dy, dth)"""
    x0, y0, t0 = p0
    x1, y1, t1 = p1
    c, s = math.cos(-t0), math.sin(-t0)
    return c * (x1 - x0) - s * (y1 - y0), s * (x1 - x0) + c * (y1 - y0), math.atan2(math.sin(t1 - t0), math.cos(t1 - t0))


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


# ---------------- 노드 ----------------
class TrapDetector(Node):

    def __init__(self):
        super().__init__('trap_detector')
        P = self.declare_parameter
        P('start_floor', 1)          # 함정에 걸리면 돌아가는 층
        P('ref_count', 5)            # 출발 기준 스캔 장수
        P('tol', 0.10)               # 점이 '겹친다'고 볼 거리 (m), LiDAR 잡음 σ 0.03 의 3배쯤
        P('jump_thresh', 0.45)       # 앞 스캔과 겹치는 비율이 이보다 낮으면 위치가 튄 것
        P('soft_thresh', 0.70)       # 이보다 낮으면 '튀었을 수도' → 출발점과 비교해 봄 (정상 주행은 0.85 이상)
        P('start_thresh', 0.70)      # 확실히 튀었을 때(jump_thresh 아래) 출발점과 이 이상 겹치면 함정
        P('start_strong', 0.85)      # 조금만 어긋났어도(soft_thresh 아래) 출발점과 이 이상 겹치면 함정
        P('min_points', 30)          # 유효한 점이 이보다 적은 스캔은 판정에 안 씀
        P('max_gap', 0.6)            # 앞 스캔과 시간 차가 이보다 크면 비교 안 함 (s)
        P('cooldown', 3.0)           # 함정 하나를 잡은 뒤 이 시간 동안은 다시 안 잡음 (s)
        P('map_frame', 'map')
        P('base_frame', 'base_footprint')
        g = lambda n: self.get_parameter(n).value
        self.g = g

        self.odom = None             # 최신 odom 자세 (x, y, yaw)
        self.moving = False
        self.settled = True
        self.floor = g('start_floor')
        self.prev = None             # (시각, 점들, odom 자세) — 바로 앞 스캔
        self.ref_pts = []
        self.ref_grid = None
        self.history = deque(maxlen=50)   # (시각, odom 자세, map 자세 or None, 층) — 정상 스캔 때 자세
        self.traps = []
        self.last_trap = -1e9
        self.stats = deque(maxlen=100)    # 최근 겹침 비율 (상태 확인용)

        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.tf_buf = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buf, self)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(Bool, '/imu_settled', lambda m: setattr(self, 'settled', m.data), 10)
        self.create_subscription(Int32, '/floor', lambda m: setattr(self, 'floor', m.data), latched)
        self.event_pub = self.create_publisher(String, '/trap_event', 10)
        self.traps_pub = self.create_publisher(String, '/traps', latched)
        self.reset_pub = self.create_publisher(Int32, '/floor_reset', 10)
        self.create_service(Trigger, '~/capture_start', self.on_capture)
        self.create_timer(5.0, self.report)
        self.get_logger().info('함정 감지 시작: 로봇이 멈춰 있는 동안 출발 기준 스캔 %d 장을 모읍니다' % g('ref_count'))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_odom(self, msg):
        p = msg.pose.pose
        self.odom = (p.position.x, p.position.y, yaw_of(p.orientation))
        t = msg.twist.twist
        self.moving = abs(t.linear.x) > 0.01 or abs(t.angular.z) > 0.02

    def on_capture(self, request, response):
        self.ref_pts, self.ref_grid = [], None
        response.success = True
        response.message = '멈춰 있는 동안 출발 기준 스캔을 다시 모읍니다'
        return response

    def map_pose(self, stamp):
        """그 시각의 map 좌표 자세 (cartographer 가 돌고 있을 때만)"""
        try:
            tf = self.tf_buf.lookup_transform(self.g('map_frame'), self.g('base_frame'), Time.from_msg(stamp))
        except Exception:
            try:
                tf = self.tf_buf.lookup_transform(self.g('map_frame'), self.g('base_frame'), Time())
            except Exception:
                return None
        tr = tf.transform
        return (tr.translation.x, tr.translation.y, yaw_of(tr.rotation))

    def on_scan(self, msg):
        if self.odom is None:
            return
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9 or self.now()
        self.last_stamp = msg.header.stamp
        pts = scan_points(msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max)
        if len(pts) < self.g('min_points'):
            self.prev = None
            return

        # 1) 출발 기준 스캔 모으기 (처음 멈춰 있을 때)
        if self.ref_grid is None:
            if not self.moving and self.settled:
                self.ref_pts.append(pts)
                if len(self.ref_pts) >= self.g('ref_count'):
                    self.ref_grid = Grid(np.concatenate(self.ref_pts), self.g('tol'))
                    self.get_logger().info('출발 기준 스캔 저장 (%d 장, 점 %d 개)'
                                           % (len(self.ref_pts), sum(len(p) for p in self.ref_pts)))
            elif self.ref_pts:
                self.get_logger().warn('출발 기준 스캔을 다 모으기 전에 움직였습니다 (%d 장으로 저장)' % len(self.ref_pts))
                self.ref_grid = Grid(np.concatenate(self.ref_pts), self.g('tol'))

        prev, self.prev = self.prev, (t, pts, self.odom)
        if prev is None or not self.settled or t - prev[0] > self.g('max_gap') or t - prev[0] <= 0:
            return

        # 2) 앞 스캔과 겹쳐 보기 (odom 이동량만큼 옮겨서)
        dx, dy, dth = relative(prev[2], self.odom)
        c = consistency(prev[1], pts, dx, dy, dth, self.g('tol'))
        self.stats.append(c)
        if c >= self.g('soft_thresh'):
            self.history.append((t, self.odom, self.map_pose(msg.header.stamp), self.floor))
            return

        # 3) 위치가 튐 → 출발 기준 스캔과 맞는지 확인
        if self.now() - self.last_trap < self.g('cooldown'):
            return
        start = best_match(self.ref_grid, pts) if self.ref_grid is not None else None
        before = self.history[-1] if self.history else (prev[0], prev[2], None, self.floor)
        jumped = c < self.g('jump_thresh')
        if start is None:                              # 출발 기준이 없으면 확실히 튄 경우만
            if jumped:
                self.on_trap(t, c, start, before)
            return
        if (jumped and start >= self.g('start_thresh')) or start >= self.g('start_strong'):
            self.on_trap(t, c, start, before)
            return
        if jumped:
            self.get_logger().warn('위치가 튀었지만 출발점 모양과 다름 (앞 스캔 겹침 %.2f, 출발점 겹침 %.2f) → 함정으로 안 봄'
                                   % (c, start))
            return
        # 애매한 경우(soft~jump 사이, 출발점과도 안 맞음)는 정상으로 보고 자세 기록
        self.history.append((t, self.odom, self.map_pose(self.last_stamp), self.floor))

    def on_trap(self, t, c, start, before):
        self.last_trap = self.now()
        bt, odom, mp, floor = before
        rec = {'t': round(t, 2), 't_before': round(bt, 2), 'floor': floor,
               'frame': 'map' if mp else 'odom',
               'x': round((mp or odom)[0], 3), 'y': round((mp or odom)[1], 3),
               'odom_x': round(odom[0], 3), 'odom_y': round(odom[1], 3),
               'scan_overlap': round(c, 2), 'start_overlap': None if start is None else round(start, 2)}
        self.traps.append(rec)
        self.event_pub.publish(String(data=json.dumps(rec, ensure_ascii=False)))
        self.traps_pub.publish(String(data=json.dumps(self.traps, ensure_ascii=False)))
        self.reset_pub.publish(Int32(data=self.g('start_floor')))
        self.prev = None
        self.history.clear()
        self.get_logger().warn('함정! %d층 (%s %.2f, %.2f) 근처 → 출발점으로 옮겨짐. 앞 스캔 겹침 %.2f, 출발점 겹침 %s'
                               % (floor, rec['frame'], rec['x'], rec['y'], c,
                                  '기준 없음' if start is None else '%.2f' % start))

    def report(self):
        if self.stats:
            s = sorted(self.stats)
            self.get_logger().debug('스캔 겹침 최근 %d 회: 최소 %.2f, 중앙 %.2f' % (len(s), s[0], s[len(s) // 2]))


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = TrapDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
