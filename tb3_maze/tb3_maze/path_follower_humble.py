"""맵 정보 기반 주행 — ROS 2 Humble · Gazebo Classic 판 (path_follower.py 의 Jazzy 판과 주행 로직 동일)

    ros2 run tb3_maze path_follower_humble --ros-args -p use_sim_time:=true -p maze:=maze_final

Jazzy 판과 다른 점 (자세한 표는 README_path_follower_humble.md):
  - 토픽 이름을 파라미터로 분리 (odom_topic, scan_topic, imu_topic, cmd_vel_topic, status_topic). 기본값은 두 판 모두 같은 이름
  - /scan · /imu 는 센서 QoS(best effort)로 구독 → 발행 쪽이 reliable 이든 best effort 이든 받음
  - Ctrl+C 처리: rclpy.signals.SignalHandlerOptions 가 없으면 기본 처리로 동작
  - 미로 txt 찾는 곳을 늘림 (Humble 원본 setup.py 는 mazes/ 를 설치하지 않음). 못 찾으면 maze_file 로 직접 지정

- 미로 파일 형식: tools/make_maze.py 가 만드는 ASCII ('+--+' 가로벽, '|' 세로벽, S 출발, E 출구 쪽 열린 테두리)
- 출발 자세 · 출구 · 함정: config/<maze>.yaml (spawn, judge.exit_x/y, traps). 파라미터로 덮어쓸 수 있음
- 위치는 /odom 만 사용 (노드 시작 순간 = 출발 자세 라고 가정. 리셋 직후에 실행하세요)
- 함정 칸은 경로 계산에서 막힌 칸으로 처리 (avoid_traps)
- 안전장치: 라이다로 앞 · 옆 벽까지 거리를 감시해서 감속 · 회피
"""
import heapq
import math
import os

import rclpy
import yaml
from geometry_msgs.msg import Pose2D, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import String

try:                                                # Humble 의 rclpy 에 없으면 기본 Ctrl+C 처리 사용 (확인 불가)
    from rclpy.signals import SignalHandlerOptions
except ImportError:
    SignalHandlerOptions = None

# ---------------- 환경별 설정 (Jazzy 판과 다를 수 있는 부분은 여기와 파라미터로만) ----------------
# 토픽: turtlebot3_gazebo 의 Gazebo Classic 모델(model-1_4.sdf)은 IMU '~/out:=imu', 라이다 '~/out:=scan',
#       diff drive 'cmd_vel' · 'odom' → 이름은 Jazzy(gz 브리지)와 같음. 네임스페이스를 쓰면 파라미터로 바꾸세요
TOPICS = {'odom_topic': '/odom', 'scan_topic': '/scan', 'imu_topic': '/imu',
          'cmd_vel_topic': '/cmd_vel', 'status_topic': '/maze_status'}
# 미로 txt 를 찾는 순서 ({share} = tb3_maze 설치 폴더, {maze} = 미로 이름). maze_file 을 주면 그것만 사용
MAZE_SEARCH = ['{share}/mazes/{maze}.txt',
               '~/ros2_ws/src/tb3_maze/mazes/{maze}.txt',
               '~/*_ws/src/tb3_maze/mazes/{maze}.txt',
               './mazes/{maze}.txt']

DIRS = [(0, 1), (1, 0), (0, -1), (-1, 0)]          # (dr, dc): 0=동, 1=남, 2=서, 3=북 (행은 위→아래)


def parse_maze(text):
    """ASCII 미로 → (행 수, 열 수, open(r, c, d) 함수, S 칸, 출구 (칸, 방향))"""
    lines = [ln.rstrip('\n') for ln in text.splitlines() if ln.strip()]
    rows = (len(lines) - 1) // 2
    cols = (len(lines[0].rstrip()) - 1) // 3

    def ch(y, x):
        return lines[y][x] if 0 <= y < len(lines) and x < len(lines[y]) else ' '

    def open_(r, c, d):
        if d == 0:
            return ch(2 * r + 1, 3 * (c + 1)) == ' '
        if d == 2:
            return ch(2 * r + 1, 3 * c) == ' '
        if d == 1:
            return ch(2 * r + 2, 3 * c + 1) == ' '
        return ch(2 * r, 3 * c + 1) == ' '

    start, exit_ = None, None
    for r in range(rows):
        for c in range(cols):
            if 'S' in lines[2 * r + 1][3 * c + 1:3 * c + 3]:
                start = (r, c)
            for d in range(4):                      # 테두리가 열린 곳 = 출구
                nr, nc = r + DIRS[d][0], c + DIRS[d][1]
                if not (0 <= nr < rows and 0 <= nc < cols) and open_(r, c, d):
                    exit_ = ((r, c), d)
    return rows, cols, open_, start, exit_


def plan(rows, cols, open_, start, goal, blocked, turn_cost):
    """(칸, 방향) 상태 다익스트라: 비용 = 칸 수 + 회전 수 × turn_cost  (= 회전을 덜 하는 최단 경로)"""
    pq = [(0.0, start, -1)]
    best, prev = {(start, -1): 0.0}, {}
    while pq:
        cost, cell, d = heapq.heappop(pq)
        if cell == goal:
            path, key = [cell], (cell, d)
            while key in prev:
                key = prev[key]
                path.append(key[0])
            return path[::-1]
        if cost > best.get((cell, d), 1e9):
            continue
        for nd in range(4):
            if not open_(cell[0], cell[1], nd):
                continue
            nxt = (cell[0] + DIRS[nd][0], cell[1] + DIRS[nd][1])
            if not (0 <= nxt[0] < rows and 0 <= nxt[1] < cols) or nxt in blocked:
                continue
            nc = cost + 1.0 + (turn_cost if d not in (-1, nd) else 0.0)
            if nc < best.get((nxt, nd), 1e9):
                best[(nxt, nd)] = nc
                prev[(nxt, nd)] = (cell, d)
                heapq.heappush(pq, (nc, nxt, nd))
    return None


def sector_min(scan, a, b):
    vals = []
    for deg in range(a, b + 1):
        i = int(round((math.radians(deg) - scan.angle_min) / scan.angle_increment)) % len(scan.ranges)
        r = scan.ranges[i]
        if math.isfinite(r) and r >= scan.range_min:
            vals.append(r)
    return min(vals) if vals else scan.range_max


class PathFollower(Node):

    def __init__(self):
        super().__init__('path_follower')
        p = self.declare_parameter
        p('maze', 'maze_practice')
        p('maze_file', '')                 # 비우면 <tb3_maze share 또는 src>/mazes/<maze>.txt
        p('config_file', '')               # 비우면 <tb3_maze share>/config/<maze>.yaml
        p('cell', 0.8)
        p('avoid_traps', True)
        p('detour_moving', True)           # config 의 움직이는 벽 자리를 지날 때 벽 반대쪽으로 비켜 감 (레벨 3)
        p('detour_shift', 0.125)           # 비켜 가는 거리 (m): 벽이 나와도 남는 통로(약 0.5 m)의 가운데
        p('detour_margin', 0.25)           # 벽 앞뒤로 이만큼 더 비켜 간 채로 달림 (m)
        p('turn_cost', 0.5)                # 경로 계산: 회전 1번 = 칸 0.5개
        p('max_speed', 0.7)                # m/s 직선 최고 속도
        p('min_speed', 0.12)               # 코너에서 최저 속도
        p('lookahead', 0.45)               # Pure Pursuit 앞보기 거리 (m)
        p('max_turn', 2.5)                 # rad/s
        p('corner_slow', 0.25)              # 코너 감속 정도 (0 = 감속 안 함)
        p('goal_ahead', 0.7)               # 출구 칸 중심에서 바깥으로 이만큼 더 간 점이 마지막 목표 (m)
        p('safe_front', 0.22)              # 앞이 이보다 가까우면 정지 후 제자리 회전 (m)
        p('safe_side', 0.20)               # 옆 벽이 이보다 가까우면 반대쪽으로 밀어냄 (m)
        p('side_gain', 4.0)
        p('corner_speed', 0.5)             # 코너(꺾이는 점)를 지날 때 속도 (m/s)
        p('decel', 1.0)                    # 코너 앞 감속에 쓰는 감속도 (m/s^2)
        p('lidar_correct', True)           # 옆 벽 거리로 위치·방향 보정 (통로 폭을 아니까)
        p('corr_gain', 0.3)                # 보정 반영 비율 (스캔 1개당)
        p('corr_max_w', 0.3)               # 회전 속도가 이보다 작을 때만 보정 (rad/s)
        p('max_lat_acc', 1.2)              # 횡가속도 한계 v*w (m/s^2). 곡률은 그대로 두고 속도를 줄임
        p('max_lin_dec', 1.0)              # 선속도 명령 감속 한계 (m/s^2). 급제동 방지 (앞 막힘 정지는 예외)
        p('use_imu', False)                # True: 방향 변화는 IMU 자이로(각속도 z) 적분값 사용 (바퀴 미끄러짐에 강함). 위치 이동량은 계속 /odom
        p('max_lin_acc', 1.0)              # 선속도 명령 가속 한계 (m/s^2)
        p('turn_no_acc', 0.5)              # |w| 가 이보다 크면 가속하지 않음 (돌면서 가속하면 바퀴가 미끄러져 odom 방향이 틀어짐)
        p('spin_lat_acc', 0.0)             # >0: 몸체가 실제로 도는 속도(IMU, 없으면 odom)로 선속도 제한 v <= 이 값 / |wz| (m/s^2). 0 = 끔
                                           #     코너 끝에서 명령보다 몸체가 더 돌며(관성·미끄러짐) 가속하면 벽 쪽으로 밀려나는 것 방지
        p('max_ang_acc', 6.0)              # 각속도 명령 변화 한계 (rad/s^2). 급정지하면 몸체가 관성으로 돌며 바퀴가 미끄러짐
        p('auto_restart', True)            # 심판의 리셋·함정 순간이동(/maze_status)을 듣고 출발점부터 다시 달림
        p('restart_delay', 2.5)            # 리셋 후 기다리는 시간 (s). 심판 start_hold(2 s) 동안 움직이면 시간 측정이 늦게 시작됨
        p('trap_restart_delay', 0.5)       # 함정 순간이동 후 기다리는 시간 (s). 시간은 계속 흐르므로 짧게
        for k, v in TOPICS.items():
            p(k, v)
        p('spawn_x', float('nan'))
        p('spawn_y', float('nan'))
        p('spawn_yaw', float('nan'))

        self.path_xy = self.build_path()
        self.seg = 0                       # 지금 따라가는 선분 번호
        self.odom_prev = None
        self.pose = None
        self.scan = None
        self.done = False
        self.state = ''
        self.blocked_since = None
        self.wz = 0.0
        self.w_prev = 0.0
        self.v_prev = 0.0
        self.restart_at = None             # 다시 출발할 시각 (기다리는 중이 아니면 None)
        self.gyro_z = 0.0
        self.odom_v = 0.0
        self.create_subscription(String, self.g('status_topic'), self.status_cb, 10)
        self.create_subscription(Odometry, self.g('odom_topic'), self.odom_cb, 10)
        self.create_subscription(LaserScan, self.g('scan_topic'), self.scan_cb, qos_profile_sensor_data)
        self.imu_yaw, self.imu_t, self.imu_yaw_at_odom = 0.0, None, None
        self.create_subscription(Imu, self.g('imu_topic'), self.imu_cb, qos_profile_sensor_data)
        self.pub = self.create_publisher(Twist, self.g('cmd_vel_topic'), 10)
        self.est_pub = self.create_publisher(Pose2D, '/path_follower/pose', 10)   # 디버그용 추정 자세
        self.create_timer(0.05, self.loop)  # 20 Hz

    def g(self, n):
        return self.get_parameter(n).value

    # ---------------- 경로 ----------------
    def build_path(self):
        maze = self.g('maze')
        try:
            from ament_index_python.packages import get_package_share_directory
            share = get_package_share_directory('tb3_maze')
        except Exception:
            share = ''
        mf = self.g('maze_file')
        if not mf:
            import glob
            for pat in MAZE_SEARCH:
                hits = sorted(glob.glob(os.path.expanduser(pat.format(share=share, maze=maze))))
                if hits:
                    mf = hits[0]
                    break
        if not mf or not os.path.exists(mf):
            raise FileNotFoundError('미로 파일 %s.txt 를 못 찾았습니다. -p maze_file:=<경로> 로 지정하세요 (찾은 곳: %s)'
                                    % (maze, ', '.join(MAZE_SEARCH)))
        cf = self.g('config_file') or os.path.join(share, 'config', maze + '.yaml')
        cfg = {}
        if os.path.exists(cf):
            with open(cf) as f:
                cfg = yaml.safe_load(f) or {}
        sp = cfg.get('spawn', {})
        sx = self.g('spawn_x') if math.isfinite(self.g('spawn_x')) else float(sp.get('x', 0.0))
        sy = self.g('spawn_y') if math.isfinite(self.g('spawn_y')) else float(sp.get('y', 0.0))
        syaw = self.g('spawn_yaw') if math.isfinite(self.g('spawn_yaw')) else float(sp.get('yaw', 0.0))
        self.spawn = (sx, sy, syaw)

        with open(mf) as f:
            rows, cols, open_, start, (goal, gdir) = parse_maze(f.read())
        C = self.g('cell')
        x0, y0 = sx - (start[1] + 0.5) * C, sy + (start[0] + 0.5) * C    # 미로 왼쪽 위 모서리 (월드)

        def center(rc):
            return (x0 + (rc[1] + 0.5) * C, y0 - (rc[0] + 0.5) * C)

        def cell_of(x, y):
            return (int((y0 - y) // C), int((x - x0) // C))

        blocked = set()
        if self.g('avoid_traps'):
            blocked = {cell_of(t['x'], t['y']) for t in cfg.get('traps', [])}
        path = plan(rows, cols, open_, start, goal, blocked, self.g('turn_cost'))
        if path is None and blocked:
            self.get_logger().warn('함정을 피하는 경로가 없어 함정을 무시하고 계산합니다')
            path = plan(rows, cols, open_, start, goal, set(), self.g('turn_cost'))
        pts = [center(c) for c in path]
        gx, gy = pts[-1]
        ga = self.g('goal_ahead')
        pts.append((gx + DIRS[gdir][1] * ga, gy - DIRS[gdir][0] * ga))
        # 꺾이는 점만 남김
        keep = [pts[0]]
        for i in range(1, len(pts) - 1):
            a, b, c = pts[i - 1], pts[i], pts[i + 1]
            if abs((b[0] - a[0]) * (c[1] - b[1]) - (b[1] - a[1]) * (c[0] - b[0])) > 1e-6:
                keep.append(b)
        keep.append(pts[-1])
        keep, self.corr_ok = self.add_detours(keep, cfg.get('moving_walls', []) if self.g('detour_moving') else [])
        self.get_logger().info('미로 %s (%dx%d), 경로 %d칸, 꺾임 %d번, 함정 칸 %s' %
                               (os.path.basename(mf), rows, cols, len(path) - 1, len(keep) - 2, sorted(blocked)))
        self.get_logger().info('경유점: ' + ' '.join('(%.1f,%.1f)' % p for p in keep))
        return keep

    def add_detours(self, pts, walls):
        """움직이는 벽이 나오는 곳을 지나는 선분에, 벽 반대쪽으로 detour_shift 만큼 비켜 간 경유점 2개를 넣음.
        반환: (새 경유점, 선분별 라이다 보정 허용 여부) — 비켜 가는 선분은 복도 가운데가 아니라 보정을 끔"""
        corr = [True] * (len(pts) - 1)
        if not walls:
            return pts, corr
        half_c = self.g('cell') / 2
        sh, mg = self.g('detour_shift'), self.g('detour_margin')
        inserts = {}                                       # 선분 번호 → [(s, x, y)]
        for w in walls:
            nx, ny = w['x2'] - w['x1'], w['y2'] - w['y1']   # 벽이 튀어나오는 방향
            nl = math.hypot(nx, ny)
            if nl < 1e-6:
                continue
            nx, ny = nx / nl, ny / nl
            for i in range(len(pts) - 1):
                (ax, ay), (bx, by) = pts[i], pts[i + 1]
                L = math.hypot(bx - ax, by - ay)
                if L < 1e-6:
                    continue
                ux, uy = (bx - ax) / L, (by - ay) / L
                if abs(ux * nx + uy * ny) > 0.1:            # 벽이 선분과 수직으로 튀어나와야 (옆 벽에서 나옴)
                    continue
                sw = (w['x1'] - ax) * ux + (w['y1'] - ay) * uy   # 선분 위 벽 위치
                lat = (w['x1'] - ax) * nx + (w['y1'] - ay) * ny  # 숨은 벽 → 선분까지 (벽 쪽이 음수)
                if not (0.0 < sw < L) or abs(-lat - half_c) > 0.15:
                    continue
                hl = (w['lx'] if abs(ux) > 0.5 else w['ly']) / 2  # 복도 방향 벽 길이의 절반
                s1, s2 = max(0.15, sw - hl - mg), min(L - 0.15, sw + hl + mg)
                if s2 <= s1:
                    continue
                for sv in (s1, s2):
                    inserts.setdefault(i, []).append((sv, ax + ux * sv + nx * sh, ay + uy * sv + ny * sh))   # 벽이 튀어나오는 방향으로 = 벽에서 멀어짐
                self.get_logger().info('움직이는 벽 %s: 선분 %d 의 %.2f~%.2f m 구간을 벽 반대쪽으로 %.3f m 비켜 감'
                                       % (w.get('name', '?'), i, s1, s2, sh))
        out, ok = [pts[0]], []
        for i in range(len(pts) - 1):
            ins = sorted(inserts.get(i, []))
            for _, x, y in ins:
                out.append((x, y))
            out.append(pts[i + 1])
            # 비켜 가는 구간이 있는 선분은 잘게 나뉜 선분 모두 복도 가운데가 아님 → 라이다 보정 끔
            ok += [False] * (len(ins) + 1) if ins else [True]
        return out, ok

    # ---------------- 위치 (odom → 월드) ----------------
    def imu_cb(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if self.imu_t is not None and 0.0 < t - self.imu_t < 0.1:
            self.imu_yaw += m.angular_velocity.z * (t - self.imu_t)
        self.imu_t = t
        self.gyro_z = m.angular_velocity.z

    def odom_cb(self, m):
        """odom 의 이동량(로봇 기준 앞·옆·회전)을 내 추정 자세에 더함. 첫 메시지 순간 = 출발 자세"""
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        x, y = m.pose.pose.position.x, m.pose.pose.position.y
        self.wz = m.twist.twist.angular.z
        self.odom_v = math.hypot(m.twist.twist.linear.x, m.twist.twist.linear.y)
        if self.odom_prev is None:
            self.odom_prev = (x, y, yaw)
            self.pose = self.spawn
            return
        px, py, pyaw = self.odom_prev
        self.odom_prev = (x, y, yaw)
        c, s = math.cos(pyaw), math.sin(pyaw)
        df, dl = c * (x - px) + s * (y - py), -s * (x - px) + c * (y - py)
        dth = math.atan2(math.sin(yaw - pyaw), math.cos(yaw - pyaw))
        if self.g('use_imu') and self.imu_t is not None:
            if self.imu_yaw_at_odom is not None:
                dth = self.imu_yaw - self.imu_yaw_at_odom
            self.imu_yaw_at_odom = self.imu_yaw
        X, Y, TH = self.pose
        c, s = math.cos(TH), math.sin(TH)
        self.pose = (X + c * df - s * dl, Y + s * df + c * dl, TH + dth)

    def scan_cb(self, m):
        self.scan = m
        # 회전 중에는 스캔(5 Hz, 늦게 도착)과 지금 방향이 어긋나므로 보정하지 않음
        if self.pose is not None and self.g('lidar_correct') and not self.done and abs(self.wz) < self.g('corr_max_w'):
            self.correct_with_walls(m)

    def correct_with_walls(self, scan):
        """직선 구간에서 옆 벽(70°·90°·110° 세 빔)이 곧은 벽이면, 벽 방향 → 방향 보정, 벽 거리 → 옆 위치 보정"""
        P = self.path_xy
        if not self.corr_ok[min(self.seg, len(self.corr_ok) - 1)]:
            return                                           # 움직이는 벽 비켜 가는 구간: 복도 가운데가 아님
        (ax, ay), (bx, by) = P[self.seg], P[self.seg + 1]
        sl = math.hypot(bx - ax, by - ay)
        if sl < 1e-6:
            return
        ux, uy = (bx - ax) / sl, (by - ay) / sl
        psi = math.atan2(uy, ux)
        X, Y, TH = self.pose
        if abs(math.atan2(math.sin(TH - psi), math.cos(TH - psi))) > math.radians(20):
            return                                           # 코너를 도는 중
        half = self.g('cell') / 2 - 0.025                    # 통로 중심 ~ 벽면 (벽 두께 0.05 m)

        def beam(deg):
            i = int(round((math.radians(deg) - scan.angle_min) / scan.angle_increment)) % len(scan.ranges)
            r = scan.ranges[i]
            return r if math.isfinite(r) and r >= scan.range_min else None
        ths, lats = [], []
        for s in (1, -1):                                    # 왼쪽, 오른쪽
            r1, r2, r0 = beam(s * 70), beam(s * 110), beam(s * 90)
            if None in (r1, r2, r0) or max(r1, r2) > 0.75:
                continue
            p1 = (r1 * math.cos(math.radians(s * 70)), r1 * math.sin(math.radians(s * 70)))
            p2 = (r2 * math.cos(math.radians(s * 110)), r2 * math.sin(math.radians(s * 110)))
            wa = math.atan2(p2[1] - p1[1], p2[0] - p1[0])
            wa = math.atan2(math.sin(wa), math.cos(wa))
            if wa > math.pi / 2:
                wa -= math.pi
            elif wa < -math.pi / 2:
                wa += math.pi
            dx, dy = p2[0] - p1[0], p2[1] - p1[1]
            d = abs(p1[0] * dy - p1[1] * dx) / math.hypot(dx, dy)  # 로봇 ~ 벽 직선 거리
            if abs(r0 * math.cos(wa) - d) > 0.03 or abs(half - d) > 0.2:
                continue                                     # 곧은 벽 하나가 아님 (모서리 · 열린 곳)
            ths.append(psi - wa)                             # 벽(=경로) 방향이 로봇 기준 wa 로 보임
            lats.append(s * (half - d))                      # 경로 왼쪽(+) 으로 벗어난 양
        if not ths:
            return
        k = self.g('corr_gain')
        th_m = sum(ths) / len(ths)
        TH += k * math.atan2(math.sin(th_m - TH), math.cos(th_m - TH))
        lat_now = -uy * (X - ax) + ux * (Y - ay)
        dlat = k * (sum(lats) / len(lats) - lat_now)
        self.pose = (X - uy * dlat, Y + ux * dlat, TH)

    # ---------------- 제어 ----------------
    def lookahead_point(self, x, y, L):
        P = self.path_xy
        # 현재 선분 끝에 가까워졌거나 다음 선분이 더 가까우면 넘어감
        def seg_info(i):                                 # (선분 위 위치 비율 t, 선분까지 거리)
            (ax, ay), (bx, by) = P[i], P[i + 1]
            t = ((x - ax) * (bx - ax) + (y - ay) * (by - ay)) / max(1e-9, (bx - ax) ** 2 + (by - ay) ** 2)
            tc = max(0.0, min(1.0, t))
            return t, math.hypot(x - (ax + tc * (bx - ax)), y - (ay + tc * (by - ay)))
        while self.seg < len(P) - 2:
            t0, d0 = seg_info(self.seg)
            t1, d1 = seg_info(self.seg + 1)
            if t0 >= 1.0 or (t1 > 0.0 and d1 < d0):
                self.seg += 1
            else:
                break
        ax, ay = P[self.seg]
        bx, by = P[self.seg + 1]
        sl = math.hypot(bx - ax, by - ay)
        t = max(0.0, min(1.0, ((x - ax) * (bx - ax) + (y - ay) * (by - ay)) / max(1e-9, sl * sl)))
        px, py = ax + t * (bx - ax), ay + t * (by - ay)
        remain, i, cx, cy = L, self.seg, px, py         # 투영점에서 경로를 따라 L 만큼 앞
        while True:
            nx, ny = P[i + 1]
            d = math.hypot(nx - cx, ny - cy)
            if d >= remain or i + 1 == len(P) - 1:
                f = min(1.0, remain / max(d, 1e-9))
                return cx + f * (nx - cx), cy + f * (ny - cy), math.hypot(P[-1][0] - x, P[-1][1] - y)
            remain -= d
            cx, cy, i = nx, ny, i + 1

    # ---------------- 리셋 후 다시 출발 ----------------
    def status_cb(self, m):
        """심판이 로봇을 출발점으로 순간이동시키면 /odom 에는 안 보이므로 (바퀴 적분값) 심판 알림으로 알아챔.
        알림 글자만 쓰고 위치 정보는 쓰지 않음. 위치는 출발점(config spawn)에서 /odom 으로 다시 적분"""
        if not self.g('auto_restart'):
            return
        if m.data.startswith('리셋!'):
            delay = self.g('restart_delay')
        elif m.data.startswith('함정!'):
            delay = self.g('trap_restart_delay')
        else:
            return
        self.done = True                   # 기다리는 동안 주행·라이다 보정 멈춤
        self.restart_at = self.get_clock().now().nanoseconds * 1e-9 + delay
        self.pub.publish(Twist())
        self.get_logger().info('심판 순간이동 감지 (%s) → %.1f 초 뒤 출발점부터 다시 출발' % (m.data.split()[0], delay))

    def restart(self):
        self.odom_prev = None              # 다음 odom 메시지 순간 = 출발 자세 (odom_cb)
        self.pose = None
        self.imu_yaw_at_odom = None
        self.seg = 0
        self.v_prev = self.w_prev = 0.0
        self.blocked_since = None
        self.state = ''
        self.done = False
        self.restart_at = None
        self.get_logger().info('다시 출발')

    def loop(self):
        if self.restart_at is not None:
            self.pub.publish(Twist())
            now = self.get_clock().now().nanoseconds * 1e-9
            still = abs(self.gyro_z) < 0.05 and self.odom_v < 0.01   # 순간이동 뒤 남은 회전이 멈출 때까지
            if now >= self.restart_at and (still or now >= self.restart_at + 3.0):
                self.restart()
            return
        if self.pose is None or self.scan is None or self.done:
            return
        x, y, th = self.pose
        self.est_pub.publish(Pose2D(x=float(x), y=float(y), theta=float(th)))
        lx, ly, dist_goal = self.lookahead_point(x, y, self.g('lookahead'))
        if dist_goal < 0.15:
            self.done = True
            self.pub.publish(Twist())
            self.get_logger().info('경로 끝 도착 (odom 기준)')
            return
        a = math.atan2(ly - y, lx - x) - th
        a = math.atan2(math.sin(a), math.cos(a))           # 앞보기 점의 방향 (로봇 기준)
        vmax, wmax = self.g('max_speed'), self.g('max_turn')
        front = sector_min(self.scan, -15, 15)
        left = sector_min(self.scan, 30, 110)
        right = sector_min(self.scan, -110, -30)
        if abs(a) > math.radians(60):                       # 크게 틀어짐 → 제자리 회전
            v, w, st = 0.0, math.copysign(wmax, a), 'ROTATE'
        else:
            v = vmax * max(0.0, 1.0 - self.g('corner_slow') * abs(a) / math.radians(60))
            if self.seg + 1 < len(self.path_xy) - 1:          # 다음 꺾이는 점까지 남은 거리로 미리 감속
                cx, cy = self.path_xy[self.seg + 1]
                dc = max(0.0, math.hypot(cx - x, cy - y) - 0.5 * self.g('lookahead'))
                v = min(v, math.sqrt(self.g('corner_speed') ** 2 + 2 * self.g('decel') * dc))
            v = max(self.g('min_speed'), v)
            L = math.hypot(lx - x, ly - y)
            k = 2.0 * math.sin(a) / max(L, 1e-3)             # Pure Pursuit 곡률
            if abs(k) > 1e-6:
                v = min(v, math.sqrt(self.g('max_lat_acc') / abs(k)))
            v = max(self.g('min_speed'), v)
            w = k * v
            st = 'TRACK'
        # 안전장치: 옆 벽 밀어내기, 앞 막힘 감속·정지
        sd = self.g('safe_side')
        if left < sd:
            w -= self.g('side_gain') * (sd - left)
            st = 'AVOID'
        if right < sd:
            w += self.g('side_gain') * (sd - right)
            st = 'AVOID'
        sf = self.g('safe_front')
        if front < sf + 0.5 * v:
            v = min(v, max(0.0, (front - sf) * 2.0))
            st = 'SLOW' if v > 0 else 'BLOCKED'
        now = self.get_clock().now().nanoseconds * 1e-9
        if st == 'BLOCKED':                                   # 1초 넘게 막혀 있으면 조금 물러나며 경로 쪽으로 회전
            self.blocked_since = self.blocked_since or now
            if now - self.blocked_since > 1.0:
                v = -0.08
                w = math.copysign(0.8 * wmax, a if abs(a) > 0.05 else (left - right))
                st = 'RECOVER'
        else:
            self.blocked_since = None
        w = max(-wmax, min(wmax, w))
        sla = self.g('spin_lat_acc')
        if sla > 0 and st not in ('BLOCKED', 'RECOVER'):
            spin = abs(self.gyro_z if (self.g('use_imu') and self.imu_t is not None) else self.wz)
            if spin > 1e-3:
                v = min(v, max(self.g('min_speed'), sla / spin))
        if st not in ('BLOCKED', 'RECOVER'):
            v = max(v, self.v_prev - self.g('max_lin_dec') * 0.05)
            acc = 0.0 if abs(self.w_prev) > self.g('turn_no_acc') else self.g('max_lin_acc')
            v = min(v, max(self.v_prev + acc * 0.05, self.g('min_speed')))
        self.v_prev = v
        dw = self.g('max_ang_acc') * 0.05                   # 제어 주기 0.05 초
        w = max(self.w_prev - dw, min(self.w_prev + dw, w))
        self.w_prev = w
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = float(v), float(w)
        self.pub.publish(cmd)
        if st != self.state:
            self.state = st
            self.get_logger().info('%-7s seg=%d pos=(%.2f,%.2f) front=%.2f L=%.2f R=%.2f' % (st, self.seg, x, y, front, left, right))

    def stop(self):
        self.pub.publish(Twist())


def main():
    if SignalHandlerOptions is not None:
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)    # Ctrl+C 때 정지 명령을 보낼 수 있게
    else:
        rclpy.init()
    node = PathFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        try:
            node.stop()
        except Exception:                                            # 컨텍스트가 이미 닫혔으면 정지 명령 못 보냄
            pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
