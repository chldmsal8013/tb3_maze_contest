"""레벨 4: IMU(+odom 속도)로 경사로를 감지하고 지금 몇 층인지 세는 노드

    ros2 run tb3_maze floor_detector --ros-args -p use_sim_time:=true

원리 (미로 크기 · 층 높이를 몰라도 동작)
  - /imu 자세(쿼터니언)에서 '로봇 앞 방향의 수직 성분' fz 를 구함 (오르막 +, 내리막 -)
  - 기울기가 tilt_on 이상이 되면 경사로 구간 시작, tilt_off 아래로 end_hold 초 머물면 끝
  - 구간 동안 높이 변화 dz = ∫ v · fz dt 를 적분 (v = /odom 바퀴 속도, 후진이면 음수라 자동 처리)
  - |dz| >= min_climb 이면 층 +1 / -1 (경사로 끝의 흔들림은 v 가 거의 0 이라 dz 가 작아 무시됨)
  - 끝난 뒤 기울기 · 각속도가 settle_hold 초 동안 잠잠해야 settled = True (그 전엔 움직이지 말 것)

발행
  /floor          std_msgs/Int32   지금 층 (1 = 출발한 층), 늦게 켠 노드도 받도록 transient_local
  /imu_settled    std_msgs/Bool    평지에서 흔들림이 가라앉았는지
  /floor_status   std_msgs/String  JSON: 상태 · 층 · 기울기 · 이번 경사로 dz · 지금까지 경사로 기록
구독
  /imu, /odom
  /floor_reset    std_msgs/Int32   층 번호 강제 지정 (예: 함정으로 출발점에 돌아갔을 때 1)
"""
import json
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Imu, LaserScan
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Int32, String

FLAT, RAMP, SETTLING = 'FLAT', 'RAMP', 'SETTLING'


def forward_z_and_tilt(qx, qy, qz, qw):
    """쿼터니언 → (fz: 앞 방향 단위벡터의 z 성분, tilt: 몸체가 수직에서 기운 각도 rad)
    오일러 각 부호 약속(ROS 는 코를 숙이면 pitch +)에 헷갈리지 않도록 회전행렬 원소를 직접 씀"""
    n = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if n < 1e-6:
        return None
    qx, qy, qz, qw = qx / n, qy / n, qz / n, qw / n
    fz = 2.0 * (qx * qz - qw * qy)                  # R[2][0]
    upz = 1.0 - 2.0 * (qx * qx + qy * qy)           # R[2][2]
    return fz, math.acos(max(-1.0, min(1.0, upz)))


class FloorTracker:
    """ROS 와 무관한 판정 로직 (가짜 데이터로 시험할 수 있게 분리)"""

    def __init__(self, initial_floor=1, tilt_on_deg=4.0, tilt_off_deg=2.0, end_hold=0.5,
                 min_climb=0.25, floor_height=0.0, settle_hold=1.5, settle_gyro=0.08):
        self.floor = initial_floor
        self.tilt_on = math.radians(tilt_on_deg)
        self.tilt_off = math.radians(tilt_off_deg)
        self.end_hold = end_hold
        self.min_climb = min_climb
        self.floor_height = floor_height        # > 0 이면 dz / floor_height 를 반올림해서 층 수 계산
        self.settle_hold = settle_hold
        self.settle_gyro = settle_gyro
        self.state = FLAT
        self.settled = True
        self.dz = 0.0                 # 이번 경사로 구간의 높이 변화 (m)
        self.dist = 0.0               # 이번 경사로 구간에서 달린 거리 (m)
        self.max_tilt = 0.0
        self.calm_since = None        # 기울기 < tilt_off 가 시작된 시각
        self.quiet_since = None       # 흔들림이 잠잠해지기 시작한 시각
        self.ramps = []               # 지나간 경사로 기록 (층 높이 · 경사로 길이를 알아내는 데 씀)
        self.rejected = []            # 층 변화로 안 친 의심 구간
        self.steep_deg = 30.0         # 이보다 가파르고
        self.min_len = 1.5            #   이보다 짧으면 층 변화로 안 침

    def update(self, t, fz, tilt, v, gyro, dt):
        """t: 시각(s), fz/tilt: 자세, v: 바퀴 선속도(m/s), gyro: 각속도 크기(rad/s), dt: 지난 호출부터의 시간
        층이 바뀌면 (이전 층, 새 층, 기록) 을 돌려줌, 아니면 None"""
        event = None
        tilted = tilt > self.tilt_on
        calm = tilt < self.tilt_off

        if self.state in (FLAT, SETTLING) and tilted:
            self.state = RAMP
            self.settled = False
            self.dz = self.dist = self.max_tilt = 0.0
            self.calm_since = None

        if self.state == RAMP:
            self.dz += v * fz * dt
            self.dist += abs(v) * dt
            self.max_tilt = max(self.max_tilt, tilt)
            if calm:
                if self.calm_since is None:
                    self.calm_since = t
                if t - self.calm_since >= self.end_hold:
                    event = self._finish_ramp(t)
            else:
                self.calm_since = None

        if self.state in (SETTLING, FLAT):
            quiet = calm and gyro < self.settle_gyro
            if not quiet:
                self.quiet_since = None
                self.settled = False
                if self.state == FLAT:
                    self.state = SETTLING
            else:
                if self.quiet_since is None:
                    self.quiet_since = t
                if t - self.quiet_since >= self.settle_hold:
                    self.state = FLAT
                    self.settled = True
        return event

    def _finish_ramp(self, t):
        self.state = SETTLING
        self.quiet_since = None
        if abs(self.dz) < self.min_climb:
            return None               # 흔들림 · 턱 · 잡음: 층 안 바뀜
        if math.degrees(self.max_tilt) > self.steep_deg and self.dist < self.min_len:
            # 짧고 매우 가파름 = 정상 경사로가 아님 (비탈에서 버티다 바퀴가 미끄러진 값일 수 있음) → 층은 그대로
            self.rejected.append({'t': round(t, 1), 'dz': round(self.dz, 3), 'length': round(self.dist, 2),
                                  'max_tilt_deg': round(math.degrees(self.max_tilt), 1)})
            return None
        if self.floor_height > 0:
            step = int(round(self.dz / self.floor_height)) or (1 if self.dz > 0 else -1)
        else:
            step = 1 if self.dz > 0 else -1
        if step < 0 and not getattr(self, 'allow_down', True):
            # 레벨 4: 내려가는 경사로에 들어가면 뒤로 밀려나게 되어 있다고 함 (팀원) → 아래층으로는 못 감. 내려간 듯한 값은 버림
            self.rejected.append({'t': round(t, 1), 'dz': round(self.dz, 3), 'length': round(self.dist, 2),
                                  'max_tilt_deg': round(math.degrees(self.max_tilt), 1), 'why': 'down'})
            return None
        old = self.floor
        self.floor += step
        rec = {'t': round(t, 1), 'from': old, 'to': self.floor, 'dz': round(self.dz, 3),
               'length': round(self.dist, 2), 'max_tilt_deg': round(math.degrees(self.max_tilt), 1)}
        self.ramps.append(rec)
        return old, self.floor, rec

    def reset(self, floor):
        self.floor = floor
        self.state = SETTLING
        self.settled = False
        self.dz = self.dist = self.max_tilt = 0.0
        self.calm_since = self.quiet_since = None


class FloorDetector(Node):

    def __init__(self):
        super().__init__('floor_detector')
        P = self.declare_parameter
        P('initial_floor', 1)
        P('allow_down', False)       # False: 층이 줄어드는 변화는 안 셈 (레벨 4 는 내려가는 경사로에서 밀려난다고 함)
        P('tilt_on_deg', 4.0)        # 이보다 기울면 경사로 시작
        P('tilt_off_deg', 2.0)       # 이보다 평평하면 경사로 끝 후보
        P('end_hold', 0.5)           # 평평한 상태가 이만큼 이어지면 경사로 끝 (s)
        P('min_climb', 0.25)         # 이보다 작게 오르내리면 층 변화로 안 봄 (m). 진짜 층 높이 0.33~0.38 m, 미끄러질 때 가짜 +0.10 m 가 나옴
        P('floor_height', 0.0)       # 층 높이를 알게 되면 넣기 (0 = 경사로 하나에 한 층)
        P('settle_hold', 1.5)        # 잠잠한 상태가 이만큼 이어지면 settled (s)
        P('settle_gyro', 0.08)       # 각속도가 이보다 작아야 잠잠 (rad/s)
        P('accel_alpha', 0.1)        # IMU 에 자세가 없을 때 가속도 저역통과 계수
        g = lambda n: self.get_parameter(n).value
        self.tr = FloorTracker(g('initial_floor'), g('tilt_on_deg'), g('tilt_off_deg'), g('end_hold'),
                               g('min_climb'), g('floor_height'), g('settle_hold'), g('settle_gyro'))
        self.tr.allow_down = g('allow_down')
        self.alpha = g('accel_alpha')

        self.v = 0.0
        self.last_t = None
        self.acc_f = None
        self.fz = self.tilt = 0.0
        self.warned_no_orient = False

        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.floor_pub = self.create_publisher(Int32, '/floor', latched)
        self.settled_pub = self.create_publisher(Bool, '/imu_settled', 10)
        self.status_pub = self.create_publisher(String, '/floor_status', 10)
        self.create_subscription(Imu, '/imu', self.on_imu, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.scan_hist = []          # (t, 앞 거리, 뒤 거리) 1 초
        self.slip = False
        self.n_slip_log = 0
        self.create_subscription(Int32, '/floor_reset', self.on_reset, 10)
        self.create_timer(0.2, self.publish_status)
        self.floor_pub.publish(Int32(data=self.tr.floor))
        self.get_logger().info('층 감지 시작: 지금 %d층' % self.tr.floor)

    def on_odom(self, msg):
        self.v = msg.twist.twist.linear.x

    @staticmethod
    def _sector(msg, d0, d1):
        n = len(msg.ranges)
        if n == 0 or msg.angle_increment == 0:
            return None
        vals = []
        for d in range(d0, d1 + 1):
            i = int(round((math.radians(d) - msg.angle_min) / msg.angle_increment)) % n
            r = msg.ranges[i]
            if math.isfinite(r) and msg.range_min <= r < msg.range_max * 0.99:
                vals.append(r)
        if len(vals) < 3:
            return None
        vals.sort()
        return vals[len(vals) // 3]

    def on_scan(self, msg):
        """바퀴 헛돎 감지: 바퀴 속도는 있는데 LiDAR 앞 · 뒤 거리가 1 초 동안 2 cm 도 안 변하면 실제로는 안 움직이는 것
        (예전 판: 비탈에 걸린 채 odom 만 20 m 감 → 높이 적분이 잘못 쌓여 가짜 층). 헛도는 동안 높이 적분에 v = 0"""
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        f, b = self._sector(msg, -15, 15), self._sector(msg, 165, 195)
        self.scan_hist = [h for h in self.scan_hist if t - h[0] <= 1.0] + [(t, f, b)]
        h0 = self.scan_hist[0]
        if t - h0[0] < 0.8 or abs(self.v) < 0.04:
            self.slip = False
            return
        ch = [abs(n - o) for n, o in ((f, h0[1]), (b, h0[2])) if n is not None and o is not None]
        slip = bool(ch) and max(ch) < 0.02
        if slip and not self.slip and self.n_slip_log < 50:
            self.n_slip_log += 1
            self.get_logger().warn('바퀴 헛돎: 바퀴 속도 %.2f m/s 인데 앞 · 뒤 거리가 1 초 동안 그대로 → 높이 계산에서 뺌' % self.v)
        self.slip = slip

    def attitude(self, msg):
        q = msg.orientation
        r = forward_z_and_tilt(q.x, q.y, q.z, q.w)
        if r is not None and msg.orientation_covariance[0] != -1.0:
            return r
        # 자세를 안 주는 IMU: 중력 방향(가속도)으로 계산. 정지/등속일 때 a_body ≈ R^T (0, 0, g)
        a = msg.linear_acceleration
        if not self.warned_no_orient:
            self.warned_no_orient = True
            self.get_logger().warn('IMU 에 자세(orientation)가 없어 가속도로 기울기를 계산합니다 (잡음이 큼)')
        if self.acc_f is None:
            self.acc_f = [a.x, a.y, a.z]
        else:
            self.acc_f = [f + self.alpha * (n - f) for f, n in zip(self.acc_f, (a.x, a.y, a.z))]
        ax, ay, az = self.acc_f
        n = math.sqrt(ax * ax + ay * ay + az * az) or 1.0
        return ax / n, math.acos(max(-1.0, min(1.0, az / n)))

    def on_imu(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if t <= 0.0:
            t = self.get_clock().now().nanoseconds * 1e-9
        dt = 0.0 if self.last_t is None else max(0.0, min(0.2, t - self.last_t))
        self.last_t = t
        self.fz, self.tilt = self.attitude(msg)
        w = msg.angular_velocity
        gyro = math.sqrt(w.x * w.x + w.y * w.y)       # 기울어지는 방향의 회전만 (제자리 회전 z 는 제외)
        was_settled = self.tr.settled
        n_rej = len(self.tr.rejected)
        ev = self.tr.update(t, self.fz, self.tilt, 0.0 if self.slip else self.v, gyro, dt)
        if len(self.tr.rejected) > n_rej:
            r = self.tr.rejected[-1]
            self.get_logger().warn('%s (높이 %+.2f m, 길이 %.2f m, 최대 %.1f°) → 층 그대로'
                                   % ('내려간 듯한 기울어짐 — 아래층으로는 못 감' if r.get('why') == 'down'
                                      else '짧고 가파른 기울어짐 — 정상 경사로가 아님', r['dz'], r['length'], r['max_tilt_deg']))
        if ev:
            old, new, rec = ev
            self.floor_pub.publish(Int32(data=new))
            self.get_logger().info('층 변화 %d → %d (높이 %+.2f m, 경사로 길이 %.2f m, 최대 기울기 %.1f°)'
                                   % (old, new, rec['dz'], rec['length'], rec['max_tilt_deg']))
        if self.tr.settled != was_settled:
            self.settled_pub.publish(Bool(data=self.tr.settled))
            self.get_logger().info('흔들림 가라앉음 — 움직여도 됨' if self.tr.settled else '기울어짐 / 흔들리는 중')

    def on_reset(self, msg):
        self.tr.reset(msg.data)
        self.floor_pub.publish(Int32(data=msg.data))
        self.get_logger().warn('층 번호를 %d 로 지정했습니다' % msg.data)

    def publish_status(self):
        tr = self.tr
        self.settled_pub.publish(Bool(data=tr.settled))
        self.status_pub.publish(String(data=json.dumps({
            'state': tr.state, 'floor': tr.floor, 'settled': tr.settled,
            'tilt_deg': round(math.degrees(self.tilt), 1),
            'slope_deg': round(math.degrees(math.asin(max(-1.0, min(1.0, self.fz)))), 1),
            'ramp_dz': round(tr.dz, 3), 'ramps': tr.ramps}, ensure_ascii=False)))


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = FloorDetector()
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
