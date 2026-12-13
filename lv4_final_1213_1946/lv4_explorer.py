"""레벨 4: 스스로 움직이는 탐색 노드 (벽 따라가기 + 경사로 · 흔들림 · 함정 · 반복 대응)

    ros2 run tb3_maze lv4_explorer --ros-args -p use_sim_time:=true
    (함께: floor_detector, floor_slam, trap_detector)

쓰는 것: /scan, /odom, /imu (+ 다른 노드가 낸 /floor, /traps, /trap_event, TF map→base_footprint)
내는 것: /cmd_vel, /explorer/status (String JSON)

상태
  WAIT      시작 대기(start_delay) · 함정 뒤 대기 · 흔들림 대기(CALM 과 같이 씀)
  SEEK      주변에 벽이 없음(1층 미로 밖 출발) → 가장 가까운 벽 쪽으로 돌아서 직진
  FOLLOW    벽 따라가기 (기본 오른손). 앞이 막히면 TURN, 따라가던 벽이 사라지면 CORNER
  TURN      제자리에서 반대쪽으로 회전 (오른손이면 왼쪽)
  CORNER    따라가던 쪽으로 크게 돌기 (벽 끝을 돌아 들어감). 한 바퀴 넘게 돌아도 벽이 없으면 SEEK
  RAMP      IMU 기울기 → 경사로: 들어온 방향을 유지하며 직진 (LiDAR 는 기울어 믿기 어려움)
  CALM      흔들림(기울기 변화가 빠름) → 멈추고 잠잠해질 때까지 기다림
함정: /traps 의 위치(같은 층, map 좌표)를 가상 벽으로 스캔에 넣어 다시 들어가지 않음
반복: 같은 칸 · 같은 방향을 loop_limit 번 지나면 오른손 ↔ 왼손 바꿈
칸 크기 모름: 달리며 복도 폭을 재서 target_dist · front_stop · wall_lost 를 맞춤 (auto_scale)
"""
import json
import math
import signal
from collections import deque

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Int32, String
import tf2_ros

from tb3_maze.frontier import GridPlanner


# ---------------- ROS 와 무관한 계산 ----------------
def sector(ranges, angle_min, inc, deg_from, deg_to, rmin, rmax, pct=10):
    """[deg_from, deg_to] 구간의 '낮은 쪽' 거리 (pct 백분위). 잡음 하나에 흔들리지 않도록 최솟값 대신 씀.
    쓸 값이 없으면 None (부채꼴 통째 빠짐일 수 있으므로 호출한 쪽에서 이전 값 유지)"""
    n = len(ranges)
    idx = [int(round((math.radians(d) - angle_min) / inc)) % n for d in range(int(deg_from), int(deg_to) + 1)]
    v = ranges[idx]
    v = v[np.isfinite(v) & (v >= rmin) & (v < rmax * 0.99)]
    if len(v) == 0:
        return None
    return float(np.percentile(v, pct))


def disc_pts(cx, cy, r, step=0.1):
    """(cx, cy) 둘레 반지름 r 안 격자점 (지도 탐색에서 벽으로 칠할 곳)"""
    g = np.arange(-r, r + 1e-6, step)
    return np.array([(cx + a, cy + b) for a in g for b in g if a * a + b * b <= r * r + 1e-9])


def add_virtual(ranges, angle_min, inc, pts):
    """로봇 기준 점들(가상 벽)을 스캔에 합침 (빔마다 더 가까운 값)"""
    if len(pts) == 0:
        return ranges
    r = np.hypot(pts[:, 0], pts[:, 1])
    a = np.arctan2(pts[:, 1], pts[:, 0])
    idx = np.round((a - angle_min) / inc).astype(int) % len(ranges)
    out = ranges.copy()
    for i, d in zip(idx, r):
        if not (out[i] < d):
            out[i] = d
    return out


def square_pts(cx, cy, half, step=0.04):
    """중심 (cx, cy), 반변 half 인 정사각형 둘레 점들"""
    s = np.arange(-half, half + 1e-9, step)
    e = np.full_like(s, half)
    xs = np.concatenate([s, s, -e, e]) + cx
    ys = np.concatenate([-e, e, s, s]) + cy
    return np.stack([xs, ys], axis=1)


def follow_cmd(d, p, hand):
    """벽 따라가기 한 걸음. d: front, front_side, side, side_back, other(반대쪽) 거리. hand: +1 오른손, -1 왼손
    반환 (v, w, 다음 상태). w 의 부호는 hand 로 뒤집음 (오른손 기준으로 생각)"""
    f, fs, s = d['front'], d['front_side'], d['side']
    if f < p['front_stop']:
        return 0.0, hand * p['turn_speed'], 'TURN'                 # 앞 막힘 → 반대쪽(오른손이면 왼쪽)으로
    if s > p['wall_lost'] and fs > p['wall_lost']:
        return 0.0, 0.0, 'CORNER'
    side = min(s, fs * math.cos(math.radians(45)))
    err = p['target_dist'] - side                                 # 벽에 가까우면 + → 벽 반대쪽으로
    w = max(-p['turn_speed'], min(p['turn_speed'], p['kp'] * err))
    v = p['forward_speed'] * (0.6 if f < 2.5 * p['front_stop'] else 1.0)   # 앞이 가까워지면 미리 감속
    return v, hand * w, 'FOLLOW'


# ---------------- 노드 ----------------
class Explorer(Node):

    def __init__(self):
        super().__init__('lv4_explorer')
        P = self.declare_parameter
        P('hand', 'right')            # 처음 따라갈 벽: right / left
        P('use_vwalls', True)         # False: 가상 벽을 LiDAR 에 그리지 않음 → 겪은 일은 Trémaux 방문 기록(점수)으로만 씀
        P('t_cell', 0.4)              # Trémaux 칸 크기 (m)
        P('t_open', 0.8)              # 갈림길: 이 방향 거리가 이보다 멀면 '열림'
        P('t_go', 0.7)                # 덜 가 본 쪽으로 들어갈 때 직진 거리 (m)
        P('t_unknown_w', 0.0)         # 하이브리드: 갈림길 방향에 SLAM 지도의 '아직 모르는 칸' 비율 × 이 값만큼 점수를 깎음 (0 = 끔)
        P('t_unknown_len', 2.5)       #   그 방향으로 이 거리(m)까지 봄 (벽에 막히면 거기까지)
        P('t_bad', 50)                # 가장자리 · 막힘 · 함정 · 빨강 · 올라온 경사로 칸에 더하는 방문 횟수
        P('fast_floor', 1)            # 이 층 이상(출구 찾는 층) 평지 지도 탐색에서만 빠르게
        P('fast_speed', 0.30)
        P('f1_fast_speed', 0.40)
        P('forward_speed', 0.22)      # m/s (교수님: 속도 제한 없음. 단 배포 심판 코드엔 0.30 감시가 있음)
        P('turn_speed', 1.2)          # rad/s
        P('ramp_speed', 0.15)         # 경사로 위 속도
        P('target_dist', 0.30)        # 따라가는 벽과 거리 (auto_scale 이 바꿈)
        P('front_stop', 0.32)         # 앞이 이보다 가까우면 TURN (auto_scale 이 바꿈)
        P('wall_lost', 0.55)          # 옆이 이보다 멀면 벽 끝 (auto_scale 이 바꿈)
        P('kp', 2.5)
        P('safety_dist', 0.17)        # 이보다 가까운 것이 앞쪽 ±70° 에 있으면 전진 멈춤 (심판 충돌 기준 0.15)
        P('corner_v_ratio', 0.70)     # CORNER: 전진 속도 비율
        P('corner_w_ratio', 0.60)     # CORNER: 회전 속도 비율 (반경 = v/w ≈ 0.21 m)
        P('seek_return', 1.5)         # SEEK: 벽이 안 보이는 채로 마지막 벽에서 이만큼 멀어지면 되돌아감
        P('seek_range', 3.0)          # SEEK: 이 안의 가장 가까운 벽으로 감
        P('auto_scale', True)
        P('ramp_tilt_deg', 5.0)       # 이보다 기울면 경사로
        P('ramp_off_deg', 3.0)        # 경사로 끝: 이보다 평평한 상태가
        P('ramp_off_hold', 0.5)       #   이 시간(s) 이어지면
        P('shake_gyro', 0.35)         # 기울기 변화 속도(rad/s)가 이보다 크면 흔들림 → CALM
        P('calm_gyro', 0.06)          # 이보다 작은 상태가 calm_hold 초 이어지면 다시 출발
        P('calm_hold', 1.5)
        P('start_delay', 3.0)         # 시작 전 대기 (trap_detector 가 출발 기준 스캔을 모을 시간)
        P('trap_pause', 2.5)          # 함정 뒤 대기
        P('trap_half', 0.40)          # 함정 가상 벽 정사각형 반변 (m)
        P('loop_cell', 0.4)           # 반복 감지 칸 크기 (m)
        P('loop_region', 1.0)         # 이전 고리 끊은 곳에서 이 거리(m) 안이면 '같은 구역'
        P('zone_radius', 1.0)         # 막힘 · 고리 끊기가 이 거리 안에 2번 이상 = 문제 구역
        P('trap_loops', 4)            # trap_window 초 안에 고리가 이만큼 = 가상 벽에 갇힘
        P('trap_window', 60.0)
        P('crest_dz', 0.10)           # 이번 비탈에서 이만큼 올랐으면 숙여짐 = 꼭대기 · 흔들림 (내리막 아님)
        P('crest_hold', 6.0)          # 꼭대기에서 숙여졌을 때 멈춰 기다리는 최대 시간 (s)
        P('settle_tilt', 2.0)         # SETTLE: 경사로를 다 오른 뒤 기울기가 이보다 작고
        P('settle_gyro', 0.05)        #         각속도가 이보다 작은 상태가
        P('settle_hold', 1.5)         #         이만큼(s) 이어지면 출발
        P('settle_roll', 1.5)         #         처음 이만큼(s)은 0.10 m/s 로 조금 더 나가 꼭대기 턱을 완전히 넘음 (턱 위에 멈추면 20 초 넘게 흔들림)
        P('settle_max', 30.0)         #         최대 대기 (s)
        P('top_guard_back', 0.30)     # 경사로를 다 오른 뒤 로봇 뒤 이 거리에 가로선 (올라온 경사로로 되돌아가지 않게)
        P('top_guard_len', 0.9)       # 그 가로선 길이 (m): 복도 폭(0.8) 정도, 길면 옆 복도까지 막음
        P('top_guard_time', 240.0)    # 그 가로선 유지 시간 (s) — 층을 다 돌고도 길이 없으면 결국 내려갈 수 있게
        P('corridor_max', 0.9)        # 고리 때 양옆이 모두 이 안이면 복도 → 벽에서 벽까지 가로선
        P('leave_max', 3.0)           # 넓은 곳 고리 → 벽을 떠나 직진하는 최대 거리 (m)
        P('stuck_half', 0.25)         # 막힌 곳 가상 벽 반변 (m)
        P('stuck_front', 0.45)        # 앞이 이보다 가까울 때만 막힘으로 봄
        P('outer_open', 3.0)          # 1층에서 반대쪽이 이보다 멀면(빈 땅) 바깥 둘레 → 고리로 안 셈
        P('loop_limit', 3)            # 같은 칸 · 방향을 이만큼 지나면 손 바꿈
        P('percentile', 10)
        P('hold_time', 0.6)           # 구간 값이 빠졌을 때 이전 값을 쓰는 최대 시간 (s)
        P('frozen_time', 8.0)         # 위치 · 방향이 이 시간 동안 그대로면 막힘
        P('stuck_time', 3.0)          # 전진 명령인데 거리값이 이 시간 동안 그대로면 막힘
        P('tip_angle', 110.0)         # 기울었을 때 오르막 방향이 앞에서 이 각도보다 벗어나 있으면(= 앞이 내려감) 가장자리
        P('edge_len', 1.2)            # 물러난 뒤 가장자리에 긋는 가상 선 길이 (m)
        P('red_margin', 0.10)         # 빨강(함정) 바닥 둘레에 더하는 여유 (m)
        P('goal_reach', 0.10)         # 초록(출구) 중심에서 이만큼 안에 들면 멈춤
        P('goal_timeout', 60.0)       # 초록으로 가다가 이 시간 안에 못 닿으면 포기
        P('look', True)               # 반대쪽 옆길이 열리면 잠깐 돌아서 카메라로 바닥 보기
        P('look_from_floor', 2)       # 이 층부터 둘러봄
        P('look_angle', 60.0)         # 둘러볼 때 도는 각도 (deg)
        P('look_open', 1.0)           # 반대쪽 거리가 이보다 멀어지면 '옆길 열림'
        P('look_cell', 0.8)           # 같은 칸(m)에서는 한 번만 둘러봄
        P('steep_down_deg', 8.0)      # 오르는 중이어도 앞이 이만큼 숙여지면 내리막 (꼭대기 넘을 때는 −4° 정도)
        P('sink_dz', 0.08)            # 이번 비탈에서 이만큼(m) 내려갔으면 내리막
        P('stall_time', 90.0)         # 지도 넓이가 이 시간(s) 동안 stall_gain 넘게 안 늘면
        P('stall_gain', 1.0)          # (m²) → '벽 근처 안 간 곳' 목표에 stall_wall_extra (m) 를 더해 아직 안 간 먼 구역(frontier)을 먼저
        P('stall_wall_extra', 6.0)    # (164624 3층: 넓이 34.5 m² 그대로 3.7 분 동안 같은 구역 벽 근처 20 번 넘게, 오른쪽 큰 구역은 나중에)
        # README: 맨 위층 출구는 막혀 있음 (가림막) → '바깥으로 뚫린 곳' 은 출구가 아니라 탑 가장자리 낭떠러지
        # (164624 5층: 출구 후보 15 번 → 가장자리 물러나기 반복, 5층 900 초 중 물러나기 466 초). 초록 바닥 · 테두리 막다른 곳으로 찾음
        P('exit_goals', False)
        P('spin_floor', 5)            # 이 층부터 도착하자마자 제자리 한 바퀴 돌며 카메라로 초록(출구) 찾기
        P('spin_time', 16.0)          # 한 바퀴 최대 시간 (s)
        P('driven_speed', 0.40)       # 2층 이상: 앞 1.2 m 경로가 모두 이미 지나간 칸이면 이 속도 (바닥이 있는 게 확인된 길)
        P('near_deadend', 2.0)        # 경로 거리 이 안의 막다른 곳은 먼 frontier 보다 먼저 확인
        P('goal_keep', 0.6)           # 새 목표 경로가 지금 목표 남은 거리 × 이 값보다 짧을 때만 목표 바꿈 (두 목표 번갈아 고르기 방지)
        P('pre_edge_ban', 0.8)        # 내리막 직전 목표 둘레 이만큼(m)은 이 층에서 다시 안 고름
        P('rear_guard', True)         # 비탈에서 뒤가 막혔으면 후진 안 함 (뒤로 넘어짐 · 헛돎 방지)
        P('rear_guard_dist', 0.20)
        P('f1_deadend', True)         # 1층 지도 탐색에서 막다른 곳 끝까지 가 보기 (경사로가 지도에 짧은 벽으로 찍힘)
        P('exit_min_floor', 2)        # 이 층부터 바깥으로 뚫린 곳을 출구 후보로 먼저 감 + 밖으로 나오면 멈춤 (1층은 출발점이 미로 밖)
        P('exit_open_rng', 2.5)       # 밖 판정: 지도에서 이 거리 안에 벽이 보이는 방향이 2개 이하 (8방향) + 스캔도 트임
        P('outside_floor', 5)         # 이 층부터 '바깥으로 뚫린 곳' 을 출구 후보로 + 탈출 판정 (README: 출구는 맨 위 5층).
                                      # 아래층에선 층 가장자리 너머(아래층이 보이는 곳)가 '바깥' 으로 보여 그쪽으로 가다 떨어짐
                                      # (013206 · 024333 2층: 출구 후보로 가다 가장자리에서 넘어짐 / 빠짐)
        P('edge_floor', 5)            # 이 층부터 바깥 테두리 쪽 막다른 곳 · 경계를 먼저 (맨 위층 출구 = 네모 둘레, README 5층)
        P('map_max_floor', 5)         # 지도 기반 탐색 · 막다른 곳 목표를 쓰는 최고 층 (1 = 예전처럼 1층만)
        P('f1_frontier', True)        # 가상 벽 없는 모드에서 1층만 지도 기반 탐색 (경사로 찾기)
        P('mode', 'wall')             # wall: 벽 따라가기 (기본) / frontier: 지도에서 안 가 본 곳 찾아가기 (레벨 4 에선 SLAM 이 틀어져 보류)
        P('explore_turn', 1.1)        # EXPLORE 제자리 회전 속도 (빨리 돌면 SLAM 방향이 틀어짐)
        P('replan', 2.0)              # 경로 다시 짜는 주기 (s)
        P('lookahead', 0.30)          # 경로 따라가기: 이만큼 앞의 경로 점을 봄
        P('deadend_tol', 0.40)        # 막다른 곳 목표는 이만큼 안이면 다녀옴
        P('goal_tol', 0.20)           # 목표 도착
        P('progress_time', 12.0)      # 이 시간 동안 목표에 0.2 m 도 못 가까워지면 그 목표 포기
        P('fallback_time', 25.0)      # 갈 목표가 없으면 이 시간 벽 따라가기 후 다시 계획
        P('down_deg', 3.0)            # 앞이 이만큼 숙여지면 내려가는 경사로
        P('allow_down', False)        # False: 절대 내려가려 하지 않음 (레벨 4 는 내려가는 경사로에서 밀려난다고 함)
        P('down_after', 4)            # 이 층에서 반복이 이만큼 생기면 내려가기도 허용
        g = lambda n: self.get_parameter(n).value
        self.g = g
        self.p = {k: g(k) for k in ('forward_speed', 'turn_speed', 'target_dist', 'front_stop', 'wall_lost', 'kp')}
        self.hand = 1 if g('hand') == 'right' else -1

        self.scan = None
        self.odom = None              # (x, y, yaw)
        self.gyaw, self.gyaw_t, self.gz_bias = 0.0, None, 0.0   # 자이로 적분 방향 (회전량 재기용)
        self.tilt = 0.0
        self.gyro = 0.0               # 기울어지는 방향 각속도 크기 (x, y 성분)
        self.floor = 1
        self.traps = []
        self.epoch = 0                # map 좌표계가 바뀔 때마다(층 변화 · 함정) +1
        self.state = 'WAIT'
        self.wait_until = None
        self.after_calm = 'FOLLOW'
        self.calm_since = None
        self.ramp_yaw = None
        self.corner_turned = 0.0
        self.last_d = {}
        self.seen_at = {}             # 구간마다 마지막으로 값이 있던 시각
        self.widths = deque(maxlen=100)
        self.width_est = None
        self.visits = {}
        self.last_cell = None
        self.t0 = None
        self.ramp_side = (None, None)
        self.flat_since = None
        self.slope = 0.0
        self.uphill = 0.0
        self.edge = None
        self.goal = None              # 초록(출구) 지도 좌표
        self.n_red_logged = 0
        self.n_backoff = 0
        self.n_stuck = 0
        self.frozen_ref = None
        self.loop_spots = []
        self.trouble = []          # (epoch, x, y, 종류): 이 층에서 막힘 · 고리 끊기가 난 곳
        self.zones = []            # (epoch, x, y): 문제 구역 (막아 둠)
        self.hand_switched = -1    # 손을 바꾼 epoch (그 층에선 다시 안 바꿈)
        self.loop_times = []       # (epoch, 시각): 갇힘 감지용
        self.leave = None          # LEAVE: {'yaw', 'start'(odom), 't'}
        self.tvis = {}             # Trémaux 방문 횟수 {(epoch, ix, iy): n} (map 좌표)
        self.t_cell_now = None     # 지금 칸
        self.t_checked = None      # 갈림길 판단을 마친 칸
        self.t_pending = []        # 새 층 지도가 생기면 점수로 옮길 odom 점들 [(epoch, pts, add)]
        self.go = None             # GO: {'yaw', 'start', 't', 'max'}
        self.outer_logged = False
        self.t_turn_acc = 0.0
        self.t_bad_ignore_until = -1.0
        self.outer_count = 0
        self.outer_last = -1e9
        self.turn_min = 0.0
        self.turn_done = 0.0
        self.odom_walls = []       # odom 좌표 가상 선 (층이 바뀌어 지도가 새로 시작돼도 유지): {'pts', 'until', 'x', 'y'}
        self.planner = GridPlanner()
        self.map_msg = None
        self.epoch_t = -1e9           # epoch 가 바뀐 시각 (그 전 지도는 버림)
        self.visited = set()          # (epoch, kx, ky) 로봇이 지나간 0.1 m 칸
        self.banned = set()           # 못 간 목표
        self.route = None             # 지금 경로 dict
        self.plan_t = -1e9
        self.prog = None              # (가장 짧았던 남은 거리, 시각)
        self.fallback_until = -1e9
        self.n_plans = 0
        self.odom_v = 0.0
        self.ramp_dz = 0.0
        self.ramp_peak = 0.0       # 이번 비탈에서 가장 높이 올라간 높이
        self.crest_since = None
        self.settle = None          # SETTLE: {'t0', 'ok'}
        self.dbg_t = 0.0          # (epoch, x, y) 고리를 끊은 곳
        self.goal_since = None
        self.goal_bad = []            # 가다가 포기한 초록 (epoch, x, y)
        self.looked = set()
        self.look = None              # (단계, 시작 yaw, 방향, 시각)
        self.other_hist = deque(maxlen=20)
        self.ramp_dir = 0             # 지금 비탈: +1 오르는 중, -1 내려가는 중, 0 모름/평지
        self.down_since = None
        self.last_wall = None
        self.returning = False
        self.vwalls = []              # 가상 벽: 고리 끊기 · 막힘 · 내려가는 경사로 (map 좌표, epoch 마다)
        self.floor_loops = 0
        self.backoff_until = 0.0
        self.stuck_since = None
        self.stuck_sig = None
        self.unstick_until = 0.0
        self.unstick_dir = 1.0

        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.tf_buf = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buf, self)
        self.create_subscription(LaserScan, '/scan', lambda m: setattr(self, 'scan', m), qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(Imu, '/imu', self.on_imu, qos_profile_sensor_data)
        self.create_subscription(Int32, '/floor', self.on_floor, latched)
        self.create_subscription(String, '/traps', lambda m: setattr(self, 'traps', json.loads(m.data)), latched)
        self.create_subscription(String, '/trap_event', self.on_trap, 10)
        self.create_subscription(String, '/color_marks', self.on_marks, latched)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, 1)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.status_pub = self.create_publisher(String, '/explorer/status', 10)
        self.dt = 0.1
        self.create_timer(self.dt, self.loop)
        self.create_timer(1.0, self.publish_status)
        self.get_logger().info('탐색 시작 준비 (%s손 벽 따라가기, %.0f 초 뒤 출발)' % ('오른' if self.hand > 0 else '왼', g('start_delay')))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # ---------------- 입력 ----------------
    def on_odom(self, m):
        q = m.pose.pose.orientation
        self.odom = (m.pose.pose.position.x, m.pose.pose.position.y,
                     math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
        self.odom_v = m.twist.twist.linear.x

    def on_imu(self, m):
        q = m.orientation
        upz = 1 - 2 * (q.x * q.x + q.y * q.y)
        self.tilt = math.degrees(math.acos(max(-1.0, min(1.0, upz))))
        fz = 2 * (q.x * q.z - q.w * q.y)                      # 앞 방향 단위벡터의 z (오르막 +)
        self.slope = math.degrees(math.asin(max(-1.0, min(1.0, fz))))
        uy = 2 * (q.y * q.z + q.w * q.x)                       # 로봇 왼쪽 단위벡터의 z
        self.uphill = math.atan2(uy, fz)                        # 로봇 기준 '오르막 방향' 각도 (0 = 앞)
        self.gyro = math.hypot(m.angular_velocity.x, m.angular_velocity.y)
        # 회전량은 odom 대신 자이로 적분으로 (odom 회전이 자이로보다 2~4% 적음: 바퀴 미끄러짐, 3층 10분에 400° 넘게 차이)
        # 멈춰 있을 때(명령 0, 바퀴 속도 0) 자이로 z 평균을 바이어스로 빼 줌
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        wz = m.angular_velocity.z
        still = abs(self.odom_v) < 0.005 and abs(getattr(self, 'last_w', 0.0)) < 1e-3 and abs(getattr(self, 'last_v', 0.0)) < 1e-3
        if still and abs(wz) < 0.02:
            self.gz_bias += 0.002 * (wz - self.gz_bias)
        if self.gyaw_t is not None and 0 < t - self.gyaw_t < 0.5:
            self.gyaw = math.atan2(math.sin(self.gyaw + (wz - self.gz_bias) * (t - self.gyaw_t)),
                                   math.cos(self.gyaw + (wz - self.gz_bias) * (t - self.gyaw_t)))
        self.gyaw_t = t

    def on_map(self, m):
        if self.now() - self.epoch_t > 2.0:                 # 층이 막 바뀌었으면 이전 SLAM 의 지도일 수 있음
            self.map_msg = m

    def on_floor(self, m):
        if m.data != self.floor:
            self.epoch += 1
            self.epoch_t = self.now()
            self.map_msg = None
            self.route = None
            self.visits.clear()
            self.floor_loops = 0
        self.floor = m.data

    def on_trap(self, m):
        ev = json.loads(m.data)
        self.get_logger().warn('함정에 걸림 (%s층 %.2f, %.2f) → 출발점에서 다시, 그 자리는 가상 벽으로 피함'
                               % (ev.get('floor'), ev.get('x', 0), ev.get('y', 0)))
        self.epoch += 1
        self.epoch_t = self.now()
        self.map_msg = None
        self.route = None
        self.visits.clear()
        self.floor_loops = 0
        self.odom_walls = []                                    # 순간이동 → odom 좌표의 가로선은 엉뚱한 곳이 됨
        self.state = 'WAIT'
        self.wait_until = self.now() + self.g('trap_pause')
        self.after_calm = 'SEEK'
        self.hand = 1 if self.g('hand') == 'right' else -1     # 처음과 같은 손으로 (가상 벽이 길을 바꿈)

    def on_marks(self, m):
        try:
            data = json.loads(m.data)
        except ValueError:
            return
        if data.get('floor') != self.floor:
            return
        # 빨강 → 가상 벽 (이번 epoch 의 색 가상 벽을 새로 만듦)
        self.vwalls = [v for v in self.vwalls if not (v.get('color') and v['epoch'] == self.epoch)]
        for mk in data.get('marks', []):
            if mk['color'] == 'red':
                half = max(0.30, mk['size'] / 2) + self.g('red_margin')
                self.vwalls.append({'epoch': self.epoch, 'x': mk['x'], 'y': mk['y'], 'arm': 0.0, 'armed': True,
                                    'color': 'red', 'pts': square_pts(mk['x'], mk['y'], half)})
            elif mk['color'] == 'green' and self.goal is None:
                if any(e == self.epoch and math.hypot(x - mk['x'], y - mk['y']) < 0.4 for e, x, y in self.goal_bad):
                    continue
                # 구멍(올라온 경사로) · 내리막 근처 '초록' 은 무시: 구멍으로 보이는 아래층 바닥 색을 초록으로 잘못 봄
                # (012856 5층: 초록이 구덩이 둘레 (7~8, 4~5) — 9 번 쫓아가다 가장자리에서 넘어짐 88°)
                if any(e == self.epoch and math.hypot(x - mk['x'], y - mk['y']) < r + 0.5
                       for e, x, y, r in getattr(self, 'nogo_c', [])) or \
                        any(e == self.epoch and math.hypot(x - mk['x'], y - mk['y']) < 1.0 for e, x, y in getattr(self, 'pits', [])):
                    if not any(e == self.epoch and math.hypot(x - mk['x'], y - mk['y']) < 0.4 for e, x, y in self.goal_bad):
                        self.goal_bad.append((self.epoch, mk['x'], mk['y']))
                        self.get_logger().warn('초록 (%.2f, %.2f) 은 구멍 · 내리막 근처 → 아래층 바닥으로 보고 무시' % (mk['x'], mk['y']))
                    continue
                self.goal = (self.epoch, mk['x'], mk['y'])
                self.goal_since = None
                self.get_logger().warn('초록(출구) 바닥 발견: map (%.2f, %.2f) → 그쪽으로 감' % (mk['x'], mk['y']))
        n_red = sum(1 for v in self.vwalls if v.get('color') and v['epoch'] == self.epoch)
        if n_red != self.n_red_logged:
            self.n_red_logged = n_red
            self.get_logger().warn('빨강(함정) 바닥 %d 곳을 가상 벽으로 피함' % n_red)

    def map_pose(self):
        try:
            tf = self.tf_buf.lookup_transform('map', 'base_footprint', Time())
        except Exception:
            return None
        st = tf.header.stamp.sec + tf.header.stamp.nanosec * 1e-9
        if self.now() - st > 1.0:
            return None                                # 꺼진 SLAM 이 남긴 오래된 좌표 (층이 바뀌는 중)
        t = tf.transform
        q = t.rotation
        return t.translation.x, t.translation.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    # ---------------- 스캔 처리 ----------------
    def distances(self, mp):
        s = self.scan
        r = np.asarray(s.ranges, dtype=float)
        # 함정 → 가상 벽 (같은 층, map 좌표가 있을 때)
        vw_on = self.g('use_vwalls')
        if vw_on and mp is not None and self.traps:
            x, y, th = mp
            c, si = math.cos(-th), math.sin(-th)
            pts = []
            for t in self.traps:
                if t.get('frame') != 'map' or t.get('floor') != self.floor:
                    continue
                dx, dy = t['x'] - x, t['y'] - y
                if math.hypot(dx, dy) > 3.0:
                    continue
                pts.append(square_pts(c * dx - si * dy, si * dx + c * dy, self.g('trap_half')))
            if pts:
                r = add_virtual(r, s.angle_min, s.angle_increment, np.concatenate(pts))
        # 빨강(함정) 바닥은 가상 벽을 안 쓰는 모드(use_vwalls:=false)에서도 늘 LiDAR 에 벽으로 넣음 (벽 따라가기 · SEEK 중에도 안 밟게)
        if mp is not None and self.vwalls and (vw_on or any(v.get('color') == 'red' for v in self.vwalls)):
            x, y, th = mp
            c, si = math.cos(-th), math.sin(-th)
            pts = []
            for vw in self.vwalls:
                if vw['epoch'] != self.epoch or (not vw_on and vw.get('color') != 'red'):
                    continue
                dx, dy = vw['x'] - x, vw['y'] - y
                dist = math.hypot(dx, dy)
                if not vw['armed']:
                    vw['armed'] = dist > vw['arm']                  # 로봇이 충분히 떠난 뒤부터 막음
                if vw['armed'] and dist < 3.5:
                    rx, ry = vw['pts'][:, 0] - x, vw['pts'][:, 1] - y
                    pts.append(np.stack([c * rx - si * ry, si * rx + c * ry], axis=1))
            if pts:
                r = add_virtual(r, s.angle_min, s.angle_increment, np.concatenate(pts))
        if vw_on and self.odom_walls:
            now = self.now()
            self.odom_walls = [w for w in self.odom_walls if w['until'] > now]
            x, y, th = self.odom
            c, si = math.cos(-th), math.sin(-th)
            pts = []
            for w in self.odom_walls:
                if math.hypot(w['x'] - x, w['y'] - y) < 3.5:
                    rx, ry = w['pts'][:, 0] - x, w['pts'][:, 1] - y
                    pts.append(np.stack([c * rx - si * ry, si * rx + c * ry], axis=1))
            if pts:
                r = add_virtual(r, s.angle_min, s.angle_increment, np.concatenate(pts))
        h = self.hand
        pct = self.g('percentile')

        def sec(a, b):
            lo, hi = (a, b) if h > 0 else (-b, -a)                  # 왼손이면 좌우 뒤집기
            return sector(r, s.angle_min, s.angle_increment, lo, hi, s.range_min, s.range_max, pct)
        raw = {'front': sec(-15, 15), 'front_side': sec(-60, -30), 'side': sec(-100, -80),
               'other': sec(80, 100), 'near': None}
        valid = r[np.isfinite(r) & (r >= s.range_min)]
        idx_front = [int(round((math.radians(a) - s.angle_min) / s.angle_increment)) % len(r) for a in range(-70, 71)]
        fr = r[idx_front]
        ok = np.isfinite(fr) & (fr >= s.range_min)
        raw['near'] = float(fr[ok].min()) if ok.any() else s.range_max
        near_ang = math.radians(range(-70, 71)[int(np.argmin(np.where(ok, fr, np.inf)))]) if ok.any() else 0.0
        d = {}
        now = self.now()
        for k, v in raw.items():
            if v is not None:
                d[k] = v
                self.seen_at[k] = now
            elif now - self.seen_at.get(k, -1e9) < self.g('hold_time'):
                d[k] = self.last_d.get(k, s.range_max)                # 잠깐 빠짐(부채꼴) → 이전 값
            else:
                d[k] = s.range_max                                    # 오래 비어 있음 → 정말 아무것도 없음
        self.last_d = d
        d['near_ang'] = near_ang
        d['r'] = r
        # 가장 가까운 벽 방향 (SEEK 용)
        if len(valid):
            i = int(np.nanargmin(np.where(np.isfinite(r) & (r >= s.range_min), r, np.inf)))
            d['nearest'] = (float(r[i]), s.angle_min + i * s.angle_increment)
            if d['nearest'][0] < self.g('seek_range'):
                self.last_wall = (self.odom[0], self.odom[1])      # 마지막으로 벽이 보였던 곳 (odom)
        else:
            d['nearest'] = (math.inf, 0.0)
        return d

    def auto_scale(self, d, w):
        """복도 폭(양옆 거리 합)을 모아 칸 크기에 맞게 거리 기준을 고침"""
        if not self.g('auto_scale') or self.state != 'FOLLOW' or abs(w) > 0.3:
            return
        width = d['side'] + d['other']
        W0 = self.width_est or 1.0
        if width < 1.3 * W0 and d['front'] > 0.6:                # 넓은 공간 · 갈림길은 빼고 복도만
            self.widths.append(width)
        if len(self.widths) >= 40 and len(self.widths) % 20 == 0:
            Wm = float(np.median(self.widths))
            W = Wm if self.width_est is None else self.width_est + 0.3 * (Wm - self.width_est)   # 천천히
            self.width_est = W
            new = {'target_dist': min(0.45, max(0.18, 0.38 * W)),
                   'front_stop': min(0.50, max(0.25, 0.40 * W))}
            new['wall_lost'] = new['target_dist'] + 0.35 * W
            if abs(new['target_dist'] - self.p['target_dist']) > 0.02:
                self.p.update(new)
                self.get_logger().info('복도 폭 %.2f m 로 보고 거리 기준 조정: target %.2f, front_stop %.2f, wall_lost %.2f'
                                       % (W, new['target_dist'], new['front_stop'], new['wall_lost']))

    def check_loop(self, mp, d):
        if mp is None or self.state != 'FOLLOW' or d['side'] > self.p['wall_lost']:
            return                                     # 벽을 따라가는 중일 때만 셈 (빈 곳에서 도는 건 안 셈)
        if self.floor <= 1 and d['other'] >= self.g('outer_open'):
            # 1층 바깥 둘레: 반대쪽이 아무것도 없는 빈 땅 = 미로 밖에서 바깥 벽을 따라가는 중 → 고리로 안 셈.
            # 바깥 벽만 꾸준히 따라가면 입구에 닿음 (25회차: 바깥 둘레를 고리로 보고 벽을 떠났다가 같은 벽으로 되돌아오기 반복)
            if not self.outer_logged:
                self.outer_logged = True
                self.get_logger().info('1층 바깥 둘레 (반대쪽 %.1f m 트임) — 고리로 세지 않고 바깥 벽을 계속 따라감' % d['other'])
                # 같은 손으로 바깥을 돌고 → 같은 입구로 들어가 → 같은 벽 덩어리를 돌고 → 다시 나오는 순환 (9 · 10번째 1층 정체)
                # → 바깥 둘레에 다시 나온 횟수(60 초 넘게 떨어진 것)가 3번째마다 손을 바꿔 다른 벽 덩어리로 들어감
                now = self.get_clock().now().nanoseconds * 1e-9
                if now - self.outer_last > 60.0:
                    self.outer_count += 1
                    if self.outer_count % 3 == 0:
                        self.switch_hand('1층 바깥 둘레로 %d 번째 다시 나옴' % self.outer_count)
                self.outer_last = now
            return
        self.outer_logged = False
        c = self.g('loop_cell')
        quad = int(((mp[2] + math.pi / 4) % (2 * math.pi)) // (math.pi / 2))
        key = (self.epoch, int(math.floor(mp[0] / c)), int(math.floor(mp[1] / c)), quad, self.hand)
        if key == self.last_cell:
            return
        self.last_cell = key
        self.visits[key] = self.visits.get(key, 0) + 1
        if self.visits[key] >= self.g('loop_limit'):
            self.visits.clear()
            self.floor_loops += 1
            # 같은 방향으로 여러 번 지난 칸 = 고리 위 → 그 칸을 막아도 다른 곳으로 가는 길은 안 끊김 (Trémaux)
            cx, cy = (key[1] + 0.5) * c, (key[2] + 0.5) * c
            half = max(c / 2, 0.55 * self.width_est) if self.width_est else c / 2   # 복도를 한 번에 막도록
            # 같은 구역에서 또 고리 → 가상 벽 둘레를 돌아가는 것 (넓은 곳 · 섬) → 벽을 더 세우지 말고 바로 손 바꿈
            now = self.now()
            self.loop_times = [(e, t) for e, t in self.loop_times if e == self.epoch and now - t < self.g('trap_window')]
            self.loop_times.append((self.epoch, now))
            if not self.g('use_vwalls'):
                cm = self.g('corridor_max')
                # 1층은 미로 밖 빈 땅에서 출발 → '넓은 곳' 의 트인 쪽이 미로 밖일 때가 많아 벽 떠나기(LEAVE)가 밖으로 끌고 나감
                # (9번째: 1층 LEAVE 4번 모두 바깥 쪽) → 1층에선 LEAVE 안 하고 손 바꾸기만
                if self.floor > 1 and not (d['side'] < cm and d['other'] < cm):
                    self.start_leave(d, '넓은 곳에서 고리 (map %.2f, %.2f)' % (cx, cy))
                elif self.floor_loops % 2 == 0:
                    self.switch_hand('이 층에서 %d 번째 반복' % self.floor_loops)
                else:
                    self.get_logger().info('고리 (map %.2f, %.2f) — 갈림길에서 덜 가 본 쪽으로 감 (Trémaux)' % (cx, cy))
                return
            if len(self.loop_times) >= self.g('trap_loops'):
                self.escape_vwalls(cx, cy)
                return
            # 이미 고리 · 문제 구역 벽이 있는 자리에서 또 고리 → 그 벽은 소용없음, 더 세우지 않음
            if any(v['epoch'] == self.epoch and v.get('why') in ('고리 끊기', '문제 구역')
                   and math.hypot(v['x'] - cx, v['y'] - cy) < v.get('half', 0.3) + 0.2 for v in self.vwalls):
                self.get_logger().info('고리 (map %.2f, %.2f) — 이미 가상 벽이 있는 곳, 더 안 세움' % (cx, cy))
                return
            cm = self.g('corridor_max')
            if not (d['side'] < cm and d['other'] < cm):
                # 넓은 곳: 가상 벽을 세우면 섬이 되어 그 둘레를 돎 → 벽을 떠나 반대쪽 트인 곳으로 직진
                self.loop_spots.append((self.epoch, cx, cy))
                self.start_leave(d, '넓은 곳에서 고리 (map %.2f, %.2f, 옆 %.2f / %.2f m)' % (cx, cy, d['side'], d['other']))
                return
            again = any(e == self.epoch and math.hypot(cx - x, cy - y) < self.g('loop_region')
                        for e, x, y in self.loop_spots)
            self.loop_spots.append((self.epoch, cx, cy))
            if again and self.hand_switched != self.epoch:
                self.switch_hand('같은 구역에서 또 고리 (map %.2f, %.2f)' % (cx, cy))
            else:
                # 손은 이미 이 층에서 바꿨음 → 오른손 ↔ 왼손을 오가면 같은 구역으로 되돌아오므로 벽을 크게 세움
                # 복도: 정사각형 대신 벽에서 벽까지 가로선 (빈틈이 없어 둘레를 돌 수 없음)
                th = mp[2]
                off = self.hand * (d['other'] - d['side']) / 2            # 로봇 왼쪽(+) 으로 복도 가운데까지
                lx, ly = mp[0] - off * math.sin(th), mp[1] + off * math.cos(th)
                self.add_vline(lx, ly, th, d['side'] + d['other'] + 0.2, arm=0.45, why='고리 끊기')
                self.vwalls[-1]['why'], self.vwalls[-1]['half'] = '고리 끊기', 0.3
                self.note_trouble(cx, cy, '고리')
                if self.floor_loops % 3 == 0 and self.hand_switched != self.epoch:
                    self.switch_hand('이 층에서 %d 번째 반복' % self.floor_loops)

    def switch_hand(self, why):
        self.hand = -self.hand
        self.hand_switched = self.epoch
        self.get_logger().warn('%s → %s손 벽 따라가기로 바꿈 (이 층에선 계속 이 손)' % (why, '오른' if self.hand > 0 else '왼'))

    def add_top_guard(self):
        """경사로를 다 올라온 직후: 로봇 바로 뒤(올라온 쪽)에 가로선. 꼭대기에서 오른손 벽 따라가기가 경사로 옆 벽 끝을 돌아
        올라온 경사로로 U턴하던 문제(22회차 3층) 방지. 층이 바뀌면 지도(map)가 새로 시작되므로 odom 좌표로 둠"""
        x, y, th = self.odom
        rs = getattr(self, 'ramp_start', None)
        L = math.hypot(x - rs[0], y - rs[1]) if rs else 0.0
        if 1.0 < L < 5.0:                       # 경사로 방향 = 비탈 시작점 → 지금 위치
            th = math.atan2(y - rs[1], x - rs[0])
        b, hw = self.g('top_guard_back'), self.g('top_guard_len') / 2
        cx, cy = x - b * math.cos(th), y - b * math.sin(th)
        t = np.arange(-hw, hw + 1e-9, 0.04)
        pts = [np.stack([cx - t * math.sin(th), cy + t * math.cos(th)], axis=1)]
        sides = ''
        if 1.0 < L < 5.0:
            # 23→24회차: 4층에서 경사로 꼭대기 옆(비스듬히)으로 다시 다가가 가장자리 물러나기 반복 →
            # 경사로 양옆에도 선을 그어 꼭대기를 ㄷ 자로 막음 (이번 주행에서 오른 비탈만 씀)
            u = np.arange(0.0, L - b + 1e-9, 0.04)
            for sgn in (-1, 1):
                ex, ey = cx - sgn * hw * math.sin(th), cy + sgn * hw * math.cos(th)
                pts.append(np.stack([ex - u * math.cos(th), ey - u * math.sin(th)], axis=1))
            sides = ' + 양옆 %.1f m' % (L - b)
        if not self.g('use_vwalls'):
            ramp = []
            if 1.0 < L < 5.0:                  # 경사로 바닥 (가운데 선 + 양옆). 꼭대기에서 0.5 m 더 아래부터 — 착지 통로는 안 막음
                u = np.arange(0.5, L - b + 1e-9, 0.2)
                for off in (-hw * 0.6, 0.0, hw * 0.6):
                    ox, oy = cx - off * math.sin(th), cy + off * math.cos(th)
                    ramp.append(np.stack([ox - u * math.cos(th), oy - u * math.sin(th)], axis=1))
            if ramp:
                self.t_pending.append((self.epoch, np.concatenate(ramp), self.g('t_bad') * 4))
            self.get_logger().warn('경사로를 다 오름 (+%.2f m) → 올라온 경사로 칸을 새 층에서 \'가지 말 곳\' 으로 기억 (가상 벽 없음)'
                                   % self.ramp_peak)
            return
        self.odom_walls.append({'pts': np.concatenate(pts), 'until': self.now() + self.g('top_guard_time'), 'x': cx, 'y': cy})
        self.get_logger().warn('경사로를 다 오름 (+%.2f m) → 올라온 경사로 꼭대기에 가로선%s (odom %.2f, %.2f, %.0f 초 유지)'
                               % (self.ramp_peak, sides, cx, cy, self.g('top_guard_time')))

    def start_leave(self, d, why):
        """따라가던 벽(손 쪽) 반대편 반원에서 가장 멀리 트인 방향으로 돌아 직진"""
        s, r = self.scan, d['r']
        ang = s.angle_min + np.arange(len(r)) * s.angle_increment
        ang = np.arctan2(np.sin(ang), np.cos(ang))
        rr = np.where(np.isfinite(r), r, s.range_max)
        side_ok = (self.hand * ang > math.radians(20)) & (self.hand * ang < math.radians(160))   # 손 반대쪽
        score = np.where(side_ok, np.minimum(rr, s.range_max) - 0.3 * np.abs(np.abs(ang) - math.pi / 2), -1)
        i = int(np.argmax(score))
        target = self.gyaw + float(ang[i])
        self.leave = {'yaw': math.atan2(math.sin(target), math.cos(target)),
                      'start': (self.odom[0], self.odom[1]), 't': self.now()}
        self.visits.clear()
        self.get_logger().warn('%s → 벽을 떠나 %+.0f° 쪽(%.1f m 트임)으로 직진' % (why, math.degrees(ang[i]), rr[i]))
        self.set_state('LEAVE', '')

    def do_leave(self, d):
        p = self.p
        lv = self.leave
        moved = math.hypot(self.odom[0] - lv['start'][0], self.odom[1] - lv['start'][1])
        err = math.atan2(math.sin(lv['yaw'] - self.gyaw), math.cos(lv['yaw'] - self.gyaw))
        if abs(err) > math.radians(15) and moved < 0.05:
            self.send(0, math.copysign(p['turn_speed'] * 0.7, err))
            if self.now() - lv['t'] > 8.0:
                lv['yaw'] = self.gyaw                    # 못 돌면 그냥 지금 방향으로
            return
        if d['front'] < p['front_stop'] * 1.5 or d['near'] < 0.2:
            self.leave = None
            self.set_state('FOLLOW', '(새 벽에 닿음)')
            return
        if moved > self.g('leave_max'):
            self.leave = None
            self.last_wall = (self.odom[0], self.odom[1])  # 여기서부터 다시 SEEK (되돌아가기 기준점 갱신)
            self.set_state('SEEK', '(%.1f m 직진, 새 벽 찾기)' % moved)
            return
        self.send(p['forward_speed'], 1.5 * err)

    def escape_vwalls(self, cx, cy):
        """짧은 시간에 고리가 몰림 = 내가 세운 가상 벽 주머니에 갇힘 → 고리 · 문제 구역 벽을 지우고 손 바꿈
        (막힘 · 가장자리 · 경사로 입구 · 함정 · 색 벽은 남김)"""
        before = len(self.vwalls)
        self.vwalls = [v for v in self.vwalls
                       if not (v['epoch'] == self.epoch and v.get('why') in ('고리 끊기', '문제 구역'))]
        self.zones = [z for z in self.zones if z[0] != self.epoch]
        self.trouble = [t for t in self.trouble if t[0] != self.epoch]
        self.loop_spots = [l for l in self.loop_spots if l[0] != self.epoch]
        self.loop_times = []
        self.visits.clear()
        self.hand = -self.hand
        self.hand_switched = self.epoch
        self.get_logger().warn('가상 벽에 갇힘 (%.0f 초 안에 고리 %d번, map %.2f, %.2f) → 고리 · 문제 구역 벽 %d개 지우고 %s손으로'
                               % (self.g('trap_window'), self.g('trap_loops'), cx, cy,
                                  before - len(self.vwalls), '오른' if self.hand > 0 else '왼'))

    def note_trouble(self, x, y, kind):
        """막힘 · 고리 끊기가 한 곳에 몰리면 그 구역을 통째로 막음 (그 층 주행 중 겪은 일만 사용)"""
        r = self.g('zone_radius')
        near = [(tx, ty) for e, tx, ty, _ in self.trouble if e == self.epoch and math.hypot(tx - x, ty - y) < r]
        self.trouble.append((self.epoch, x, y, kind))
        if not near:
            return
        if any(e == self.epoch and math.hypot(zx - x, zy - y) < r for e, zx, zy in self.zones):
            return
        pts = near + [(x, y)]
        zx, zy = sum(p[0] for p in pts) / len(pts), sum(p[1] for p in pts) / len(pts)
        self.zones.append((self.epoch, zx, zy))
        half = min(0.45, max(0.3, 0.45 * self.width_est)) if self.width_est else 0.3
        self.get_logger().warn('문제 구역 (막힘 · 고리 %d번 몰림): %d층 map (%.2f, %.2f) → 통째로 막음' % (len(pts), self.floor, zx, zy))
        self.add_vwall(zx, zy, half, arm=0.2 + half, why='문제 구역')

    def down_ok(self):
        """내려가도 되나: 출발한 층(1층) 이하에선 절대 안 됨, 위층에선 위로 가는 길을 못 찾을 때만"""
        if not self.g('allow_down'):
            return False       # 레벨 4: 내려가는 경사로에 들어가면 뒤로 밀려나게 되어 있다고 함 (팀원) → 내려가려 하지 않음
        return self.floor > 1 and self.floor_loops >= self.g('down_after')

    def start_backoff(self, now, why):
        self.ramp_yaw = self.gyaw
        self.backoff_until = now + 8.0
        self.flat_since = None
        # 비탈/가장자리 시작점과 내리막 방향(지도 기준)을 기억 → 물러난 뒤 그 가장자리를 따라 선 모양 가상 벽
        mp = self.map_pose()
        self.edge = None
        if mp is not None and self.tilt > 2.0:
            self.edge = (mp[0], mp[1], mp[2] + self.uphill + math.pi)
            # 지도 탐색이 물러난 내리막으로 다시 경로를 잡지 않게, 내리막 쪽 0.5 m 앞 반지름 0.5 m 를 벽으로 (SLAM 시험 11: 같은 내리막 6번)
            # 3층 넓은 내리막은 둘레 여러 곳(서로 1 m 안팎)에서 들어감 (SLAM 시험 12: 3층 물러나기 6 · 11번, 3층에서 80~200 초)
            # → 같은 층에서 1.5 m 안에 물러난 곳이 또 있으면 그 무리 가운데에 반지름 1.0 m 를 더 벽으로
            da = self.edge[2]
            # 내리막은 길이 약 2.5 m → 원 하나(앞 1 m)로는 비탈 다른 곳으로 다시 들어감 (SLAM 시험 16: 3층 물러나기 11 · 4층 6번)
            # → 내리막 방향으로 0.4~1.9 m 를 반지름 0.3 m 원 여러 개(폭 0.6 m 띠)로: 비탈은 길게, 옆 통로는 안 막음
            band = [(self.epoch, mp[0] + k * math.cos(da), mp[1] + k * math.sin(da), 0.3)
                    for k in (0.4, 0.7, 1.0, 1.3, 1.6, 1.9)]
            self.nogo_c = getattr(self, 'nogo_c', []) + band
            pit = (self.epoch, mp[0] + 1.0 * math.cos(da), mp[1] + 1.0 * math.sin(da))
            self.pits = [q for q in getattr(self, 'pits', []) if q[0] == self.epoch] + [pit]
            near = [q for q in self.pits if math.hypot(q[1] - pit[1], q[2] - pit[2]) < 2.0]
            if len(near) >= 3:
                cx = sum(q[1] for q in near) / len(near); cy = sum(q[2] for q in near) / len(near)
                n = 0
                for dx in range(-15, 16):
                    for dy in range(-15, 16):
                        if dx * dx + dy * dy <= 225:
                            self.banned.add((self.epoch, int(math.floor(cx / 0.1)) + dx, int(math.floor(cy / 0.1)) + dy)); n += 1
                # 구덩이 '안' (물러난 가장자리에서 내리막 쪽 1 m 점들의 가운데) 반지름 0.5 m 는 벽으로: 건너편 목표로 가는 길이 구덩이를 지나감
                # (000922 3층: 건너편 목표 (y -5) 를 계속 골라 같은 구덩이에서 6 번 물러나고 감시 종료).
                # 예전 반지름 1.0 m 원은 물러난 자리(복도) 가운데라 통로를 막았음 — 이건 비탈 안쪽이라 통로는 안 막음
                self.nogo_c = getattr(self, 'nogo_c', []) + [(self.epoch, cx, cy, 0.5)]
                self.get_logger().warn('%d층 같은 내리막(구덩이) 둘레에서 %d 번 물러남 → (%.2f, %.2f) 둘레 1.5 m 는 목표로 안 고름'
                                       % (self.floor, len(near), cx, cy))
            # 내리막에 들어가기 직전 목표는 내리막 너머일 가능성이 큼 → 이 층에서 다시 안 고름
            rt = getattr(self, 'route', None)
            if rt and rt.get('goal') is not None:
                gx, gy = rt['goal']
                # 반지름 0.3 → 0.8 m: 내리막 너머 frontier 는 바로 옆 칸이 또 뽑힘
                # (164624 · 164649 3층: (-1.27, 2.35) 를 빼자 0.3~0.5 m 옆 (-0.63, 2.74) · (-0.55, 2.64) 로 다시 가 같은 내리막)
                rb = int(round(self.g('pre_edge_ban') / 0.1))
                for dx in range(-rb, rb + 1):
                    for dy in range(-rb, rb + 1):
                        if dx * dx + dy * dy <= rb * rb:
                            self.banned.add((self.epoch, int(math.floor(gx / 0.1)) + dx, int(math.floor(gy / 0.1)) + dy))
                self.get_logger().info('내리막 직전 목표 (%.2f, %.2f) 는 이 층에서 다시 안 고름 · 내리막 방향 띠 1.9 m 를 지도 탐색 벽으로' % (gx, gy))
            # (반지름 1.0 m 무리 원은 뺌: 통로 폭 약 0.8 m 라 위층 경사로 가는 통로까지 막음 — SLAM 시험 15, 3층 정체 2판)
            self.route = None
            self.plan_t = -1e9
        self.n_backoff += 1
        self.backoff_start = now
        # 옆으로 기울어짐(오르막이 옆쪽) = 경사로 옆 가장자리로 바퀴가 빠지는 중 → 돌지 말고 지나온 길로 곧장 후진
        up_rel = abs(math.atan2(math.sin(self.uphill), math.cos(self.uphill)))
        self.side_tilt = self.tilt > 2.0 and math.radians(55) < up_rel < math.radians(150)
        self.set_state('BACKOFF', why + (' [옆 가장자리 → 곧장 후진]' if self.side_tilt else ''))
        self.send(0, 0)

    def add_vwall(self, x, y, half, arm, why):
        if not self.g('use_vwalls'):
            self.t_mark_pts(square_pts(x, y, half), self.g('t_bad'), why)
            return
        self.vwalls.append({'epoch': self.epoch, 'x': x, 'y': y, 'arm': arm, 'armed': arm <= 0,
                            'pts': square_pts(x, y, half), 'why': why, 'half': half})
        self.get_logger().warn('가상 벽 추가 (%s): %d층 map (%.2f, %.2f) 반변 %.2f m' % (why, self.floor, x, y, half))

    def add_vline(self, x, y, ang, length, arm, why):
        """(x, y) 를 지나고 방향 ang 에 수직인 길이 length 의 선 (가장자리 · 경사로 입구 막기)"""
        t = np.arange(-length / 2, length / 2 + 1e-9, 0.04)
        px, py = -math.sin(ang), math.cos(ang)
        pts = np.stack([x + t * px, y + t * py], axis=1)
        if not self.g('use_vwalls'):
            self.t_mark_pts(pts, self.g('t_bad'), why)
            return
        self.vwalls.append({'epoch': self.epoch, 'x': x, 'y': y, 'arm': arm, 'armed': arm <= 0, 'pts': pts})
        self.get_logger().warn('가상 선 추가 (%s): %d층 map (%.2f, %.2f) 길이 %.1f m, 수직 방향 %.0f°'
                               % (why, self.floor, x, y, length, math.degrees(ang)))

    def ahead(self, mp, dist):
        return mp[0] + dist * math.cos(mp[2]), mp[1] + dist * math.sin(mp[2])

    def check_frozen(self, now, d):
        """명령과 상관없이 odom 위치 · 방향이 frozen_time 동안 그대로면 막힘 (두 명령이 서로 상쇄돼 멈춘 경우 등)"""
        if self.state in ('WAIT', 'CALM', 'DONE', 'SETTLE') or now < self.unstick_until:
            self.frozen_ref = None
            return
        x, y, th = self.odom
        if self.frozen_ref is None or math.hypot(x - self.frozen_ref[0], y - self.frozen_ref[1]) > 0.03 \
                or abs(math.atan2(math.sin(th - self.frozen_ref[2]), math.cos(th - self.frozen_ref[2]))) > math.radians(5):
            self.frozen_ref = (x, y, th, now)
            return
        if now - self.frozen_ref[3] > self.g('frozen_time'):
            self.unstick_until = now + 1.5
            self.unstick_dir = -math.copysign(1.0, d['near_ang']) if abs(d['near_ang']) > 0.05 else self.hand
            self.frozen_ref = None
            self.n_stuck += 1
            self.get_logger().warn('%.0f 초 동안 제자리 (상태 %s) → 조금 물러났다가 다시' % (self.g('frozen_time'), self.state))

    def track_stuck(self, v, d):
        """앞으로 가라고 하는데 거리값이 그대로면 막힌 것 (바퀴 odom 은 헛돌아도 움직였다고 함)"""
        now = self.now()
        sig = (round(d['front'], 2), round(d['side'], 2), round(d['other'], 2), round(self.tilt, 0))
        if v < 0.05 or d['front'] > self.g('stuck_front'):
            # 앞이 트였는데 거리값이 그대로인 건 곧은 벽 하나만 보며 따라가는 경우 (빈 땅 · 미로 바깥) → 막힘 아님.
            # 레벨 4 에서 실제로 막힌 경우는 모두 앞 0.15~0.17 m
            self.stuck_since, self.stuck_sig = None, sig
            return
        if self.stuck_sig is None or max(abs(a - b) for a, b in zip(sig, self.stuck_sig)) > 0.04:
            self.stuck_since, self.stuck_sig = now, sig
        elif now - (self.stuck_since or now) > self.g('stuck_time'):
            self.unstick_until = now + 1.2
            self.unstick_dir = -math.copysign(1.0, d['near_ang']) if abs(d['near_ang']) > 0.05 else self.hand
            self.stuck_since, self.stuck_sig = None, None
            self.n_stuck += 1
            self.get_logger().warn('막힌 것 같음 (%.0f 초 동안 거리값 그대로) → 조금 물러났다가 다시' % self.g('stuck_time'))
            mp = self.map_pose()
            if mp is not None and self.state != 'RAMP':     # LiDAR 아래의 낮은 장애물 → 기억
                h = self.g('stuck_half')
                bx, by = self.ahead(mp, 0.15 + h)          # 로봇과 안 겹치게 그만큼 앞에
                self.add_vwall(bx, by, h, arm=0.0, why='막힘')
                self.note_trouble(bx, by, '막힘')

    # ---------------- 제어 ----------------
    def send(self, v, w):
        # 비탈 위에서 뒤가 막혔는데 후진하면 뒤 턱 · 벽을 타고 뒤로 넘어감
        # (164649 3층: 골짜기 빠져나오기의 '오르막 쪽으로 0.06 후진' 이 뒤 0.12 m 벽으로 → 기울기 13° → 60° → 102°.
        #  155052 3층: 뒤 0.12 m 벽에 −0.15 후진을 180 초 = 헛돎)
        # → 어떤 동작이든 비탈(2° 넘음)에서 뒤 0.20 m 안이 막혔으면 후진 대신, 앞이 트였으면 옆이 넓은 쪽으로 천천히 앞으로 비켜 남
        if v < 0 and self.tilt > 2.0 and self.scan is not None and self.g('rear_guard'):
            s_ = self.scan
            a_ = np.asarray(s_.ranges, dtype=float)
            rear = sector(a_, s_.angle_min, s_.angle_increment, 155, 205, s_.range_min, s_.range_max, 10)
            if rear is not None and rear < self.g('rear_guard_dist'):
                fr = sector(a_, s_.angle_min, s_.angle_increment, -20, 20, s_.range_min, s_.range_max, 10)
                sl = sector(a_, s_.angle_min, s_.angle_increment, 60, 120, s_.range_min, s_.range_max, 30) or 3.5
                sr = sector(a_, s_.angle_min, s_.angle_increment, 240, 300, s_.range_min, s_.range_max, 30) or 3.5
                if fr is None or fr > 0.30:
                    v, w = 0.05, (0.4 if sl >= sr else -0.4)
                else:
                    v, w = 0.0, 0.0
                now_ = self.now()
                if now_ - getattr(self, 'rg_log_t', -1e9) > 2.0:
                    self.rg_log_t = now_
                    self.get_logger().warn('비탈 %.1f° 에서 뒤 %.2f m 막힘 → 후진 대신 %s' % (
                        self.tilt, rear, '앞으로 %s 쪽 비켜 남' % ('왼' if w > 0 else '오른') if v > 0 else '멈춤 (앞도 막힘)'))
        m = Twist()
        m.linear.x, m.angular.z = float(v), float(w)
        self.last_v, self.last_w = float(v), float(w)
        self.cmd_pub.publish(m)

    def set_state(self, st, why=''):
        if st != self.state:
            self.get_logger().info('%-6s → %-6s %s' % (self.state, st, why))
            self.state = st

    def loop(self):
        if self.scan is None or self.odom is None:
            return
        now = self.now()
        if self.t0 is None:
            self.t0 = now
            self.wait_until = now + self.g('start_delay')
            self.after_calm = 'SEEK'

        # 가장자리 · 옆으로 기울어짐: 오르막이 앞쪽이 아니면 비탈을 오르는 게 아님 → 흔들림 대기보다 먼저 물러남
        if self.tilt > self.g('ramp_tilt_deg') and abs(self.uphill) > math.radians(self.g('tip_angle')) \
                and self.ramp_dir <= 0 and not self.down_ok() and self.ramp_peak <= self.g('crest_dz') \
                and self.state in ('FOLLOW', 'CORNER', 'TURN', 'SEEK', 'RAMP', 'EXPLORE', 'LEAVE', 'GO'):
            self.start_backoff(now, '(기울어짐 %.1f°, 오르막 방향 %.0f° → 가장자리에서 물러남)'
                               % (self.tilt, math.degrees(self.uphill)))
            return
        # 흔들림 → 무엇을 하든 멈추고 기다림
        # 경사로를 다 오른 직후: 꼭대기 흔들림(최대 약 17°, 느릴 수 있음)이 끝날 때까지 제자리 (가장자리 판단 안 함)
        if self.state == 'SETTLE':
            st = self.settle
            if now - st['t0'] < self.g('settle_roll'):
                s_ = self.scan
                f = sector(np.asarray(s_.ranges, dtype=float), s_.angle_min, s_.angle_increment, -20, 20,
                           s_.range_min, s_.range_max, 30)
                self.send(0.10 if (f is None or f > 0.40) else 0.0, 0.0)
                return
            self.send(0, 0)
            calm = self.tilt < self.g('settle_tilt') and self.gyro < self.g('settle_gyro')
            st['ok'] = (st['ok'] or now) if calm else None
            if (st['ok'] and now - st['ok'] >= self.g('settle_hold')) or now - st['t0'] > self.g('settle_max'):
                self.get_logger().info('꼭대기 흔들림 끝 (%.0f 초 기다림, 기울기 %.1f°)' % (now - st['t0'], self.tilt))
                self.settle = None
                self.ramp_dir = 0
                self.ramp_peak = 0.0
                self.ramp_dz = 0.0
                self.frozen_ref = None          # SETTLE 은 check_frozen 앞에서 끝나므로 멈춰 있던 시간이 남아 있음 → 초기화
                self.set_state('FOLLOW', '(새 층에서 출발)')
                self.spin_pending = self.now()
                self.floor_start_t = self.now()
            return
        if self.gyro > self.g('shake_gyro') and self.state not in ('CALM', 'WAIT', 'BACKOFF'):
            self.after_calm = 'RAMP' if self.state == 'RAMP' else ('FOLLOW' if self.state != 'SEEK' else 'SEEK')
            self.calm_since = None
            self.calm_t0 = now
            self.set_state('CALM', '(흔들림 %.2f rad/s)' % self.gyro)

        if self.state == 'WAIT':
            self.send(0, 0)
            if now >= self.wait_until:
                self.set_state(self.after_calm, '(대기 끝)')
            return
        if self.state == 'CALM':
            self.send(0, 0)
            # 비탈에 걸린 채 흔들림이 안 멎으면 계속 기다리지 않음 (185129 3층: 44° 까지 기운 뒤 CALM 88 초, 4층 도착 직후 CALM 75 초)
            # → 12 초 넘으면 흔들림 기준을 3 배로 완화
            cg = self.g('calm_gyro') * (3.0 if now - getattr(self, 'calm_t0', now) > 12.0 else 1.0)
            if self.gyro < cg:
                self.calm_since = self.calm_since or now
                if now - self.calm_since >= self.g('calm_hold'):
                    nxt = 'RAMP' if self.tilt > self.g('ramp_tilt_deg') else \
                        ('FOLLOW' if self.after_calm == 'RAMP' else self.after_calm)
                    if nxt == 'RAMP' and self.slope < -self.g('down_deg') and self.ramp_dir <= 0 and not self.down_ok():
                        self.start_backoff(now, '(잠잠해짐, 내리막 %.1f°)' % self.slope)
                        return
                    if nxt == 'RAMP' and (self.after_calm != 'RAMP' or self.ramp_yaw is None):
                        self.ramp_yaw = self.gyaw               # 경사로 아래에서 멈췄다면 지금 방향으로 오름
                    self.set_state(nxt, '(잠잠해짐, 기울기 %.1f°)' % self.tilt)
            else:
                self.calm_since = None
            return

        mp = self.map_pose()
        d = self.distances(mp)

        self.check_frozen(now, d)
        if now < self.unstick_until:                                 # 막힘 풀기: 뒤로 + 조금 돌기
            if self.tilt > 3.0:
                # 비탈 위에선 돌지 않고 오르막 쪽(평지 쪽)으로만 천천히 (001844 3층: 비탈 12~15° 에서 막힘 풀기로 돌다 넘어짐 116°)
                self.send(0.06 * (1.0 if math.cos(self.uphill) > 0 else -1.0), 0.0)
            else:
                self.send(-0.08, 0.5 * self.unstick_dir)
            return

        if self.state == 'BACKOFF':                                  # 내려가는 경사로에서 뒤로 빠져나오기
            if now - getattr(self, 'bo_log_t', -1e9) >= 1.0:          # 넘어지는 과정을 보려고 1초마다 기록
                self.bo_log_t = now
                s0 = self.scan
                rr = sector(np.asarray(s0.ranges, dtype=float), s0.angle_min, s0.angle_increment,
                            155, 205, s0.range_min, s0.range_max, 10) if s0 is not None else None
                self.get_logger().info('  물러나기: %.1f s 기울기 %.1f° 오르막 %+.0f° 옆=%s 뒤 %s 앞 %.2f 명령 v %+.2f w %+.2f odom (%.2f, %.2f, %.0f°)' % (
                    now - getattr(self, 'backoff_start', now), self.tilt, math.degrees(math.atan2(math.sin(self.uphill), math.cos(self.uphill))),
                    getattr(self, 'side_tilt', False), '%.2f' % rr if rr is not None else '-', d['front'],
                    getattr(self, 'last_v', 0.0), getattr(self, 'last_w', 0.0), self.odom[0], self.odom[1], math.degrees(self.odom[2])))
            # 걸림 감지 (SLAM 시험 4 B · 5 B: 후진 중 odom 은 20 m 가는데 기울기 · 높이 · 스캔은 그대로 = 바퀴만 헛돎)
            # odom 은 안 믿고 기울기와 LiDAR 앞 거리가 3 초 넘게 안 변하면 걸린 것 → 다른 동작을 2 초씩 돌아가며 시도
            if self.tilt > 2.0 and math.isfinite(d['front']):
                snap = getattr(self, 'jam_snap', None)
                if snap is None or abs(self.tilt - snap[1]) > 0.8 or abs(d['front'] - snap[2]) > 0.05:
                    self.jam_snap = (now, self.tilt, d['front'])
                    self.jam_k = -1
                elif now - snap[0] > 3.0:
                    k = int((now - snap[0] - 3.0) // 2.0)
                    up_rel = abs(math.atan2(math.sin(self.uphill), math.cos(self.uphill)))
                    if up_rel > math.pi / 2:
                        # 오르막이 뒤쪽 → 앞은 내리막이라 '앞으로' 는 더 처박힘 (SLAM 시험 7: 17° → 34°) → 후진만
                        moves = [(-0.18, 0.6), (-0.18, -0.6), (-0.22, 0.0)]
                        names = ['왼쪽으로 돌며 후진', '오른쪽으로 돌며 후진', '곧장 세게 후진']
                    else:
                        moves = [(0.10, 0.0), (-0.15, 0.8), (-0.15, -0.8), (0.0, 1.2)]
                        names = ['앞으로 조금', '왼쪽으로 돌며 후진', '오른쪽으로 돌며 후진', '제자리 회전']
                    k %= len(moves)
                    if k != getattr(self, 'jam_k', -1):
                        self.jam_k = k
                        self.get_logger().info('걸림: 기울기 %.1f° 앞 %.2f m 가 %.0f 초째 그대로 → %s' % (
                            self.tilt, d['front'], now - snap[0], names[k]))
                    self.send(*moves[k])
                    return
            else:
                self.jam_snap = None
            # 골짜기 감지 (SLAM 시험 8: 같은 자리에서 오르막 방향이 앞 ↔ 뒤로 계속 바뀌며 기울기 0~17° 오락가락 76 초)
            # 30 초 안에 4 번 넘게 바뀌면 → 기울기 잦아들 때 트인 옆쪽으로 약 90° 돌고 앞으로 빠져나옴
            if self.tilt > 5.0:
                upf = abs(math.atan2(math.sin(self.uphill), math.cos(self.uphill))) < math.pi / 2
                if getattr(self, 'tr_last', None) is not None and upf != self.tr_last:
                    self.tr_flips = [t for t in getattr(self, 'tr_flips', []) if now - t < 30.0] + [now]
                self.tr_last = upf
            tr = getattr(self, 'tr_mode', None)
            if tr is None and len([t for t in getattr(self, 'tr_flips', []) if now - t < 30.0]) >= 4:
                s_ = self.scan
                a_ = np.asarray(s_.ranges, dtype=float)
                sl = sector(a_, s_.angle_min, s_.angle_increment, 60, 120, s_.range_min, s_.range_max, 30)
                sr = sector(a_, s_.angle_min, s_.angle_increment, 240, 300, s_.range_min, s_.range_max, 30)
                sl = 3.5 if sl is None else sl
                sr = 3.5 if sr is None else sr
                sgn = 1.0 if sl >= sr else -1.0
                # LiDAR 로는 낭떠러지가 '트인 곳'으로 보임 → 더 트인 쪽을 고르면 구덩이로 떨어짐
                # (235851 3층: 골짜기 빠져나오기로 돌아 앞으로 가다 구덩이에 빠져 옆으로 넘어짐, 기울기 90°)
                # → 지도 기준 내리막 방향을 알면, 내리막에서 먼 쪽(오르막 쪽)으로
                mp_ = self.map_pose()
                if self.edge is not None and mp_ is not None:
                    da = self.edge[2]
                    sgn = 1.0 if math.cos(mp_[2] + math.pi / 2 - da) <= math.cos(mp_[2] - math.pi / 2 - da) else -1.0
                if (sl if sgn > 0 else sr) < 0.4:
                    # 고른 쪽이 0.4 m 안에 벽 → 돌아 나갈 자리가 없음. 돌지 말고 원래대로 오르막 쪽으로 물러나기만
                    # (030916 3층: 0.23 m 쪽으로 돌아 나가자마자 옆 낭떠러지로 떨어짐 82°)
                    self.tr_flips = []
                    self.get_logger().warn('골짜기: 빠져나갈 쪽이 %.2f m 로 좁음 → 돌지 않고 계속 물러남' % (sl if sgn > 0 else sr))
                    tr = None
                else:
                    tr = self.tr_mode = {'t': now, 'yaw0': self.gyaw, 'sgn': sgn, 'phase': 'turn'}
                    self.tr_flips = []
                    self.get_logger().warn('골짜기: 오르막 방향이 30 초에 4 번 넘게 앞뒤로 바뀜 → %s 쪽(%.2f m)으로 돌아 빠져나옴'
                                           % ('왼' if tr['sgn'] > 0 else '오른', sl if sgn > 0 else sr))
            if tr is not None:
                if now - tr['t'] > 15.0:
                    self.tr_mode = None
                    self.get_logger().warn('골짜기 빠져나오기 15 초 넘음 → 원래 물러나기로')
                else:
                    if tr['phase'] == 'turn':
                        turned = abs(math.atan2(math.sin(self.gyaw - tr['yaw0']), math.cos(self.gyaw - tr['yaw0'])))
                        if turned < math.radians(80):
                            if self.tilt < 4.0:
                                self.send(0.0, tr['sgn'] * 0.9)
                            else:
                                # 비탈 위에서 멈춰 서 있어도 가장자리면 미끄러져 넘어짐 (014155 3층: 명령 0 인 채 10° → 145°)
                                # → 돌지 말고 오르막 쪽(평지 쪽)으로 천천히
                                self.send(0.06 * (1.0 if math.cos(self.uphill) > 0 else -1.0), 0.0)
                            return
                        tr['phase'] = 'go'
                        tr['tg'] = now
                    if now - tr['tg'] < 4.0 and d['front'] > 0.3:
                        if self.tilt > 4.0 or getattr(self, 'gyro', 0.0) > 0.4:
                            # 나가다 다시 기울면 (가장자리) 그 자리에서 멈추고 원래 물러나기로
                            self.tr_mode = None
                            self.send(0.0, 0.0)
                            return
                        self.send(0.10, 0.0)
                        return
                    self.tr_mode = None
                    # 벽 따라가기(LiDAR 만)는 구멍 · 내리막을 모름 → 지도가 있으면 지도 탐색(구멍 원 · 내리막 띠를 피함)으로
                    self.plan_t = -1e9
                    self.set_state('EXPLORE' if self.map_msg is not None else 'FOLLOW', '(골짜기에서 옆으로 빠져나옴)')
                    return
            if self.tilt > 2.0:
                # 비탈 위: 오르막이 정확히 뒤쪽에 오게 돌면서 후진 (옆으로 걸쳐 있어도 비탈에서 빠져나옴)
                err = math.atan2(math.sin(self.uphill - math.pi), math.cos(self.uphill - math.pi))
                k = 1.5
            else:
                err = math.atan2(math.sin(self.ramp_yaw - self.gyaw), math.cos(self.ramp_yaw - self.gyaw))
                k = 1.5
            if self.tilt < self.g('ramp_off_deg'):
                if not self.flat_since:
                    self.flat_since = now
                    self.backoff_until = max(self.backoff_until, now + 3.2)
            else:
                self.flat_since = None
            # 평지에 닿고도 3 초(약 0.3 m) 더 후진한 뒤 돎 — 가장자리 위에서 제자리로 돌면 바퀴가 빠져 넘어짐 (7번째: 기울기 70°)
            hard_end = now > self.backoff_until + 17.0
            if (self.flat_since and now - self.flat_since > 3.0) or (now > self.backoff_until and self.tilt < self.g('ramp_off_deg')) or hard_end:
                self.flat_since = None
                if self.edge is not None:
                    ex, ey, ea = self.edge
                    self.add_vline(ex + 0.15 * math.cos(ea), ey + 0.15 * math.sin(ea), ea, self.g('edge_len'),
                                   arm=0.0, why='내리막 · 가장자리')
                elif mp is not None:
                    self.add_vwall(*self.ahead(mp, 0.35), 0.25, arm=0.0, why='내려가는 경사로 입구')
                self.turn_min = 2.4         # 내리막 쪽(앞이 트여 보임)으로 바로 다시 가지 않게 최소 140° 돌고 나서 판단
                self.turn_done = 0.0
                self.set_state('TURN', '(내려가는 경사로에서 물러남)')
            else:
                s_ = self.scan
                rear = sector(np.asarray(s_.ranges, dtype=float), s_.angle_min, s_.angle_increment,
                              155, 205, s_.range_min, s_.range_max, 10)
                v_back = -0.10 if (rear is None or rear > 0.20) else 0.0   # 뒤에 벽이면 후진 안 함
                if self.tilt > 2.0 and getattr(self, 'side_tilt', False) and now - self.backoff_start < 6.0 \
                        and v_back < 0:
                    # 경사로 옆 가장자리: 회전하면 빠진 바퀴 쪽으로 넘어감 (SLAM 시험 2판: 기울기 −40°, 71°) → 방향 그대로 후진
                    self.send(-0.12, 0.0)
                    return
                # 뒤 거리가 1 초 사이 3 cm 넘게 줄면 진짜 벽 · 턱이 다가오는 것 (경사면은 로봇과 같이 기울어 거리가 그대로)
                self.rear_hist = [(t, r_) for t, r_ in getattr(self, 'rear_hist', []) if now - t <= 1.0] + [(now, rear)]
                r_old = self.rear_hist[0][1]
                rear_closing = rear is not None and r_old is not None and r_old - rear > 0.03
                if self.tilt >= 10.0 and abs(err) <= math.radians(35) and not getattr(self, 'side_tilt', False) \
                        and not rear_closing:
                    # 내리막에 앞을 향해 섬 (SLAM 시험 4 B: 기울기 14.9° 고정, 뒤 0.12 m = 경사면을 벽으로 읽음,
                    # −0.05 로는 못 올라옴) → 뒤 거리값 무시하고 세게 후진.
                    # 10° 미만 · 뒤가 다가오면 안 씀 (SLAM 시험 11: 기울기 5~8°, 뒤 0.27 → 0.13 m 인데 후진 → 뒤로 뒤집힘 116°)
                    self.send(-0.15, max(-0.35, min(0.35, err)))
                    return
                if rear_closing and (rear is not None and rear < 0.20) and self.tilt > 2.0:
                    self.send(0.06 if d['front'] > 0.25 else 0.0, 0.0)     # 뒤에 진짜 막힘이 다가옴 → 후진 멈추고 앞으로 조금
                    return
                if self.tilt > 2.0:
                    # 비탈 위에서 제자리로 돌면 바퀴가 빠져 넘어짐 (8번째: 기울기 117°) → 늘 움직이면서 천천히 돎
                    if abs(err) <= math.pi / 2:
                        if v_back >= 0 and self.tilt < 10.0:
                            # 뒤가 진짜 막힘 (SLAM 시험 6: 뒤 0.18 m 에서 −0.05 후진 + 회전 → 뒤쪽 가장자리로 떨어져 82°)
                            # → 후진 · 회전 안 하고 앞으로 조금 나와 공간 만들기
                            self.send(0.06 if d['front'] > 0.25 else 0.0, 0.0)
                            return
                        self.send(v_back if v_back < 0 else -0.05, max(-0.35, min(0.35, err)))
                    else:                                           # 오르막이 앞쪽 → 앞으로 올라가 빠져나옴
                        up = math.atan2(math.sin(self.uphill), math.cos(self.uphill))
                        self.send(0.06 if d['front'] > 0.25 else 0.0, max(-0.35, min(0.35, up)))
                    return
                if abs(err) > math.radians(35):
                    v_back = 0.0                                    # 먼저 방향부터 맞춤
                self.send(v_back, max(-0.8, min(0.8, k * err)))
                return

        # 경사로: 기울었으면 방향 유지하며 직진 (끝 판정은 ramp_off_deg 아래로 ramp_off_hold 초)
        on_ramp = self.tilt > self.g('ramp_tilt_deg')
        if self.state == 'RAMP' and not on_ramp:
            if self.tilt > self.g('ramp_off_deg'):
                on_ramp = True
                self.flat_since = None
            else:
                self.flat_since = self.flat_since or now
                on_ramp = now - self.flat_since < self.g('ramp_off_hold')
        # 이번 비탈을 오르는 중인지: 처음으로 |경사| 가 2배 문턱을 넘을 때의 부호로 정함
        if on_ramp:
            if self.ramp_dir == 0 and abs(self.slope) > 2 * self.g('down_deg'):
                self.ramp_dir = 1 if self.slope > 0 else -1
        elif self.state != 'BACKOFF':
            self.ramp_dir = 0
        # 이번 비탈에서 실제로 오르내린 높이 (바퀴 속도 × 앞 방향 기울기): 앞을 보고 내려가든 뒤로 밀려 내려가든 음수
        if on_ramp or self.state in ('RAMP', 'BACKOFF'):
            self.ramp_dz += (0.0 if self.slipping(now) else self.odom_v) * math.sin(math.radians(self.slope)) * self.dt
            self.ramp_peak = max(self.ramp_peak, self.ramp_dz)
        else:
            self.ramp_dz = 0.0
            self.ramp_peak = 0.0
        # 이미 crest_dz 넘게 올라왔음 = 꼭대기 근처. 여기서 앞이 숙여지는 건 넘어가는 순간 · 경사로 끝 흔들림 (20회차: +0.34 m 에서 −14°)
        crest = self.ramp_peak > self.g('crest_dz')
        sinking = self.ramp_dz < -self.g('sink_dz')
        down_now = on_ramp and not crest and ((self.slope < -self.g('down_deg') and self.ramp_dir <= 0)
                                              or self.slope < -self.g('steep_down_deg') or sinking)
        self.down_since = (self.down_since or now) if down_now else None
        # 오르막 꼭대기(넘어갈 때 잠깐 앞이 숙여짐)는 내리막이 아님 → 오르는 중이면 무시, 0.3초 이어져야 인정
        if down_now and now - self.down_since >= 0.3 and not self.down_ok() \
                and self.state in ('RAMP', 'FOLLOW', 'CORNER', 'TURN', 'SEEK', 'EXPLORE', 'LEAVE', 'GO'):
            self.down_since = None
            self.start_backoff(now, '(내려가는 경사로 %.1f°, 이번 비탈 높이 %+.2f m → 위로 가는 길 먼저 찾기)'
                               % (self.slope, self.ramp_dz))
            self.ramp_dz = 0.0
            return
        # 꼭대기에서 숙여짐 → 물러나지 말고 멈춰서 흔들림이 끝나길 기다림. 오래 가면 천천히 앞으로 (평지로 넘어감)
        if crest and on_ramp and self.slope < -self.g('down_deg') and self.state == 'RAMP':
            if self.crest_since is None:
                self.crest_since = now
                self.get_logger().warn('꼭대기에서 숙여짐 (경사 %.1f°, 이번 비탈 +%.2f m 오름) → 물러나지 않고 멈춰 기다림'
                                       % (self.slope, self.ramp_peak))
            if now - self.crest_since < self.g('crest_hold'):
                self.send(0, 0)
            else:
                self.send(0.08, 0)
            return
        self.crest_since = None
        if on_ramp and now - self.dbg_t > 0.5:                          # 비탈 위 진단 기록 (0.5초마다)
            self.dbg_t = now
            self.get_logger().info('  비탈: 상태 %s 기울기 %.1f° 경사 %+.1f° 오르막방향 %+.0f° dir %+d 높이 %+.2f m v %.2f'
                                   % (self.state, self.tilt, self.slope, math.degrees(self.uphill), self.ramp_dir,
                                      self.ramp_dz, self.odom_v))
        if on_ramp:
            if self.state != 'RAMP':
                if self.ramp_peak < 0.05:                                  # 새 비탈 시작점 (odom) — 꼭대기 울타리용
                    self.ramp_start = (self.odom[0], self.odom[1])
                self.ramp_yaw = self.gyaw
                self.ramp_side = (d['side'] if d['side'] < 1.0 else None, d['other'] if d['other'] < 1.0 else None)
                self.set_state('RAMP', '(기울기 %.1f°)' % self.tilt)
            # 오르는 중: IMU 의 오르막 방향을 바로 정면으로 (비스듬히 들어와도 똑바로 오름)
            if self.ramp_dir >= 0 and self.tilt > 4.0 and abs(self.uphill) < math.radians(self.g('tip_angle')):
                self.ramp_yaw = self.gyaw + self.uphill
            err = math.atan2(math.sin(self.ramp_yaw - self.gyaw), math.cos(self.ramp_yaw - self.gyaw))
            if abs(err) > math.radians(30):                          # 많이 어긋남 → 제자리에서 먼저 돌기
                self.track_stuck(0.0, d)
                self.send(0.0, math.copysign(0.8, err))
                return
            w = 1.5 * err
            # 옆 벽: 경사로 위쪽에선 LiDAR 가 벽보다 높아져 안 보일 수 있음 → 보이는 쪽만 씀
            s_ok, o_ok = d['side'] < 1.0, d['other'] < 1.0
            lat = 0.0                                                # + 면 '따라가는 쪽' 벽에서 멀어지라는 뜻
            if s_ok and o_ok:
                lat = (d['other'] - d['side']) / 2                  # 가운데로
            elif s_ok and self.ramp_side[0] is not None:
                lat = self.ramp_side[0] - d['side']                 # 들어올 때 거리 유지
            elif o_ok and self.ramp_side[1] is not None:
                lat = d['other'] - self.ramp_side[1]
            w += self.hand * 2.0 * max(-0.2, min(0.2, lat))
            v = self.g('ramp_speed')
            if d['near'] < self.g('safety_dist'):
                if abs(d['near_ang']) < math.radians(35):
                    v = 0.0                                          # 정면에 벽 → 멈추고 돌기
                else:
                    v = 0.5 * self.g('ramp_speed')                   # 옆 벽 → 천천히 계속
                w = -math.copysign(0.7, d['near_ang'])               # 벽 반대쪽으로 (방향 유지보다 우선)
            self.track_stuck(v, d)
            self.send(v, max(-0.8, min(0.8, w)))
            return
        if self.state == 'RAMP':
            self.flat_since = None
            if self.ramp_peak > self.g('crest_dz'):
                self.add_top_guard()
                self.settle = {'t0': now, 'ok': None}
                self.set_state('SETTLE', '(경사로 끝, 다 오름 +%.2f m → 흔들림 끝날 때까지 멈춤)' % self.ramp_peak)
                self.send(0, 0)
                return
            self.set_state('FOLLOW', '(경사로 끝)')

        self.check_loop(mp, d)
        p = self.p
        h = self.hand

        if self.state == 'DONE':
            self.send(0, 0)
            return
        if self.check_escape(now, mp):
            return
        if self.goal is not None and self.goal[0] != self.epoch:
            self.goal = None
        if self.goal is not None and mp is not None:
            if self.go_goal(now, mp, d):
                return
        if self.do_spin(now):
            return
        if self.state == 'LOOK' or (self.state == 'FOLLOW' and self.tilt < 3.0 and self.want_look(mp, d)):
            if self.do_look(now):
                return
        if mp is not None:
            self.mark_visited(mp)
        # 1층 전용 지도 기반 탐색: 벽 따라가기 · 갈림길만으론 경사로로 가는 통로에 들어갈지가 운 (1층 통과율 약 40%)
        # → 주행 중 만든 SLAM 지도에서 미로 안(벽에 둘러싸인) 안 가 본 경계로 직접 경로를 잡아 감
        f1 = self.g('f1_frontier') and self.floor <= self.g('map_max_floor') and not self.g('use_vwalls')
        if (self.g('mode') == 'frontier' or f1) and self.state in ('FOLLOW', 'CORNER', 'TURN', 'EXPLORE') \
                and now >= self.fallback_until and mp is not None and self.map_msg is not None:
            if self.explore(now, mp, d):
                return

        if not self.g('use_vwalls') and mp is not None:
            self.t_apply_pending(mp)
            self.t_visit(mp)
            if self.state == 'GO':
                self.do_go(d)
                return
            if self.state in ('FOLLOW', 'CORNER', 'LEAVE') and self.t_bad_ahead(mp, 3.0 if now < self.t_bad_ignore_until else 1.0):
                # '가지 말 곳'(내리막 가장자리 · 올라온 경사로 · 막힘 · 함정)이 바로 앞 → 앞이 막힌 것처럼 돌아섬.
                # LiDAR 값은 안 바꾸고 갈 방향만 바꿈 (하이브리드 2번째: 벽을 따라 내리막 가장자리로 계속 다시 감)
                self.leave = None
                self.set_state('TURN', '(앞이 가지 말 곳)')
                self.send(0, self.hand * self.p['turn_speed'])
                return
            if self.state == 'FOLLOW' and self.t_junction(mp, d):
                return

        if self.state == 'LEAVE':
            if self.leave is None:
                self.set_state('FOLLOW', '')
            else:
                self.do_leave(d)
                return

        if self.state == 'SEEK':
            rng, ang = d['nearest']
            if rng < self.g('seek_range'):
                self.returning = False
            if d['side'] < p['wall_lost'] or d['front'] < p['front_stop']:
                self.set_state('FOLLOW', '(벽 찾음)')
            elif rng >= self.g('seek_range') and self.last_wall is not None and \
                    math.hypot(self.odom[0] - self.last_wall[0], self.odom[1] - self.last_wall[1]) > self.g('seek_return'):
                # 아무것도 안 보이는데 벽에서 멀어짐 → 미로 밖으로 나가는 중. 마지막으로 벽을 본 곳으로 돌아감
                bx, by = self.last_wall[0] - self.odom[0], self.last_wall[1] - self.odom[1]
                err = math.atan2(math.sin(math.atan2(by, bx) - self.odom[2]), math.cos(math.atan2(by, bx) - self.odom[2]))
                if not self.returning:
                    self.returning = True
                    self.get_logger().warn('벽이 안 보이는 곳으로 %.1f m 나옴 → 마지막으로 벽을 본 곳으로 돌아감'
                                           % self.g('seek_return'))
                if abs(err) > math.radians(20):
                    self.send(0, math.copysign(p['turn_speed'] * 0.7, err))
                else:
                    self.send(p['forward_speed'], 1.5 * err)
                return
            elif rng < self.g('seek_range') and abs(ang) > math.radians(15) and abs(ang) < math.radians(345):
                a = math.atan2(math.sin(ang), math.cos(ang))
                self.send(0, math.copysign(p['turn_speed'] * 0.7, a))
                return
            else:
                self.send(p['forward_speed'], 0)
                return

        if self.state == 'TURN' and self.turn_min > 0 and self.tilt > self.g('ramp_off_deg'):
            self.backoff_until = now + 8.0
            self.set_state('BACKOFF', '(돌다가 다시 기울어짐 → 회전 멈추고 후진)')
            self.send(0, 0)
            return
        if self.state == 'TURN':
            bad = (not self.g('use_vwalls') and mp is not None
                   and self.t_bad_ahead(mp, 3.0 if now < self.t_bad_ignore_until else 1.0))
            if bad:
                self.t_turn_acc += p['turn_speed'] * self.dt
                if self.t_turn_acc > 2 * math.pi:          # 한 바퀴 돌아도 다 가지 말 곳 → 10초 동안 무시하고 나감
                    self.t_turn_acc = 0.0
                    self.t_bad_ignore_until = now + 10.0
                    self.get_logger().warn('사방이 가지 말 곳 → 10 초 동안 무시하고 벽 따라감')
                    # 같은 자리에서 또 갇히면 둘레 0.8 m 의 '가지 말 곳' 을 지움 (3층 도착 지점에서 15분 갇힘:
                    # 무시 중에도 올라온 경사로(+200)는 피해서 못 빠져나옴. 내리막이면 BACKOFF 가 다시 잡아 줌)
                    last = getattr(self, 't_surround_at', None)
                    if last is not None and math.hypot(mp[0] - last[0], mp[1] - last[1]) < 1.0:
                        ep, cx, cy = self.t_key(mp[0], mp[1])
                        n = 0
                        for k in list(self.tvis):
                            if self.tvis[k] >= self.g('t_bad') and k[0] == ep \
                                    and math.hypot(k[1] - cx, k[2] - cy) * self.g('t_cell') <= 0.8:
                                self.tvis[k] = 1; n += 1
                        self.get_logger().warn('같은 자리에서 또 사방이 가지 말 곳 → 둘레 0.8 m 의 가지 말 곳 %d 칸 지움' % n)
                        self.t_surround_at = None
                    else:
                        self.t_surround_at = (mp[0], mp[1])
                    bad = False
            self.turn_done += p['turn_speed'] * self.dt
            if self.turn_done < self.turn_min:
                bad = True
            if not bad and d['front'] > p['front_stop'] * 1.3 and d['front_side'] > p['target_dist']:
                self.t_turn_acc = 0.0
                self.turn_min = 0.0
                self.set_state('FOLLOW', '(앞 열림)')
            else:
                self.send(0, h * p['turn_speed'])
                return

        if self.state == 'CORNER':
            if d['front'] < p['front_stop']:
                self.set_state('TURN', '(돌다가 앞 막힘)')
                self.send(0, h * p['turn_speed'])
                return
            if d['side'] < 0.85 * p['wall_lost'] or d['front_side'] < 0.85 * p['wall_lost']:
                self.set_state('FOLLOW', '(벽 다시 찾음)')
            else:
                w = -h * p['turn_speed'] * self.g('corner_w_ratio')
                self.corner_turned += abs(w) * self.dt
                if self.corner_turned > 2.2 * math.pi:
                    self.corner_turned = 0.0
                    self.set_state('SEEK', '(한 바퀴 넘게 돌아도 벽 없음)')
                    return
                v = p['forward_speed'] * self.g('corner_v_ratio')
                if d['near'] < self.g('safety_dist'):
                    v, w = 0.0, -math.copysign(p['turn_speed'] * 0.8, d['near_ang'] or -h)
                self.send(v, w)
                return

        # FOLLOW
        self.corner_turned = 0.0
        v, w, nxt = follow_cmd(d, p, h)
        if nxt != 'FOLLOW':
            self.set_state(nxt, 'front=%.2f side=%.2f' % (d['front'], d['side']))
            self.send(0, w)
            return
        if d['near'] < self.g('safety_dist'):                       # 너무 가까움 → 전진 멈추고 그 반대쪽으로 돌기
            v = 0.0
            w = -math.copysign(p['turn_speed'] * 0.8, d['near_ang']) if abs(d['near_ang']) > 0.05 else h * p['turn_speed']
        self.auto_scale(d, w)
        self.track_stuck(v, d)
        self.send(v, w)

    # ---------------- Trémaux (가상 벽 없는 모드) ----------------
    def t_key(self, x, y):
        c = self.g('t_cell')
        return (self.epoch, int(math.floor(x / c)), int(math.floor(y / c)))

    def t_mark_pts(self, pts, add, why):
        keys = {self.t_key(px, py) for px, py in pts}
        for k in keys:
            self.tvis[k] = self.tvis.get(k, 0) + add
        self.get_logger().warn('가지 말 곳으로 기억 (%s): %d층 칸 %d개 (+%d)' % (why, self.floor, len(keys), add))

    def t_apply_pending(self, mp):
        """꼭대기에서 기억한 경사로(odom) → 새 층 지도가 생긴 뒤 map 좌표로 옮겨 점수로"""
        if not self.t_pending:
            return
        keep = []
        for ep, pts, add in self.t_pending:
            if ep == self.epoch:
                keep.append((ep, pts, add))            # 아직 층이 안 바뀜 (흔들림 기다리는 중)
                continue
            if self.now() - self.epoch_t < 3.0:
                keep.append((ep, pts, add))            # 새 SLAM 이 막 켜짐
                continue
            ox, oy, oth = self.odom
            dth = mp[2] - oth
            c, s_ = math.cos(dth), math.sin(dth)
            rx, ry = pts[:, 0] - ox, pts[:, 1] - oy
            mpts = np.stack([mp[0] + c * rx - s_ * ry, mp[1] + s_ * rx + c * ry], axis=1)
            self.t_mark_pts(mpts, add, '올라온 경사로')
            # 지도 탐색에도: 올라온 경사로 자리는 이 층 바닥에 뚫린 구멍 (양옆은 0.35 m 낭떠러지).
            # 3층에서 넘어지거나 빠진 3판(235851 · 001844 · 003323) 모두 이 구멍 가장자리 (기울기 28~38°, 경사로 8° 보다 가파름)
            # → 구멍 자리(꼭대기 0.5 m 아래부터)를 반지름 0.25 m 원들로 지도 탐색 벽에
            # 가운데 줄만, 꼭대기 0.8 m 아래부터, 반지름 0.10 m (지도 탐색이 벽에서 0.2 m 더 띄우므로 실제 막는 폭 약 0.6 m = 구멍 폭 안).
            # 처음엔 3 줄 · 0.25 m 였는데 막는 폭이 1.3 m 라 구멍 옆 통로까지 막음 (005509 3층: 지도 8 m² 에서 5 분 '갈 곳 없음')
            # → 013206 2층: 가운데 줄만으론 구멍 옆 가장자리(±0.4 m)를 못 막아 옆으로 다가가 넘어짐 (84~102°).
            #   3 줄(±0.27 m) · 반지름 0.10 m → 막는 폭 ±0.57 m: 구멍(폭 약 0.8 m) + 로봇 반폭. 옆 복도와는 벽(이미 지도에 있음)으로 나뉘어 영향 적음
            mid = mpts
            disc = [(self.epoch, float(x_), float(y_), 0.10) for x_, y_ in mid[::2]]
            self.nogo_c = getattr(self, 'nogo_c', []) + disc
            self.ramp_hole = [(self.epoch, float(x_), float(y_)) for x_, y_ in mid[::2]]
            self.get_logger().info('올라온 경사로 구멍 자리 원 %d 개를 지도 탐색 벽으로' % len(disc))
        self.t_pending = keep

    def t_bad_ahead(self, mp, mult=1.0):
        for dist in (0.3, 0.5):
            k = self.t_key(mp[0] + dist * math.cos(mp[2]), mp[1] + dist * math.sin(mp[2]))
            if k != self.t_cell_now and self.tvis.get(k, 0) >= self.g('t_bad') * mult:
                return True
        return False

    def t_visit(self, mp):
        k = self.t_key(mp[0], mp[1])
        if k != self.t_cell_now:
            self.t_cell_now = k
            self.tvis[k] = self.tvis.get(k, 0) + 1

    def t_unknown(self, mp, ang):
        """SLAM 지도(주행 중 직접 만든 것)에서 갈림길 방향 ang 으로 0.8 m 들어간 점부터 빈 칸을 따라 퍼져 나가(반경 t_unknown_len)
        만나는 '경계 칸'(빈 칸인데 옆이 모르는 칸) 수 → 0~1. 로봇 주변 0.6 m 는 못 지나가게 해서 다른 갈래로 새지 않게 함.
        (직선으로만 보면 LiDAR 가 벽까지 이미 다 봐서 늘 0 이었음 → 모르는 곳은 모퉁이 너머에 있음)"""
        m = self.map_msg
        if m is None:
            return 0.0
        info = m.info
        res, W, H = info.resolution, info.width, info.height
        if getattr(self, '_grid_stamp', None) is not m:
            self._grid = np.asarray(m.data, dtype=np.int8).reshape(H, W)
            self._grid_stamp = m
            # 벽(점유 칸) 0.5 m 안인지 표 — 미로 밖 빈 땅의 경계(벽 없는 허허벌판)는 '모르는 곳' 으로 안 셈
            k = max(1, int(0.5 / info.resolution))
            occ = (self._grid >= 50).astype(np.int32)
            c = np.pad(occ, ((1, 0), (1, 0))).cumsum(0).cumsum(1)
            ys = np.clip(np.arange(H) - k, 0, H); ye = np.clip(np.arange(H) + k + 1, 0, H)
            xs = np.clip(np.arange(W) - k, 0, W); xe = np.clip(np.arange(W) + k + 1, 0, W)
            self._near_wall = (c[ye][:, xe] - c[ys][:, xe] - c[ye][:, xs] + c[ys][:, xs]) > 0
        g = self._grid
        nw = self._near_wall
        ox, oy = info.origin.position.x, info.origin.position.y
        cell = lambda x, y: (int((x - ox) / res), int((y - oy) / res))
        sx, sy = cell(mp[0] + 0.8 * math.cos(ang), mp[1] + 0.8 * math.sin(ang))
        rx, ry = cell(mp[0], mp[1])
        R = int(self.g('t_unknown_len') / res)
        block = int(0.6 / res)                      # 갈림길 한가운데 모서리(복도 0.7 m → 약 0.5 m)까지 막음
        free = lambda v: 0 <= v < 50
        if not (0 <= sx < W and 0 <= sy < H) or not free(g[sy, sx]):
            return 0.0
        from collections import deque
        seen = {(sx, sy)}
        q = deque([(sx, sy)])
        front = 0
        while q:
            x, y = q.popleft()
            edge = False
            for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                nx, ny = x + dx, y + dy
                if not (0 <= nx < W and 0 <= ny < H):
                    edge = True
                    continue
                v = g[ny, nx]
                if v < 0:
                    edge = True
                    continue
                if (nx, ny) in seen or not free(v):
                    continue
                if (nx - rx) ** 2 + (ny - ry) ** 2 <= block * block:
                    continue                                   # 로봇 자리로 되돌아 다른 갈래로 새지 않게
                if (nx - sx) ** 2 + (ny - sy) ** 2 > R * R:
                    continue
                seen.add((nx, ny))
                q.append((nx, ny))
            front += edge and nw[y, x]
        return min(1.0, front / 40.0)

    def t_score(self, mp, ang):
        """map 방향 ang 으로 0.8 · 1.2 m 앞 칸의 방문 횟수 (+ 함정 · 빨강 가까우면 큰 점수)
        하이브리드(t_unknown_w > 0): 그 방향에 모르는 칸이 많을수록 점수를 깎음 → 넓게 열린 미지 구역을 먼저"""
        sc = 0.0
        if self.g('t_unknown_w') > 0:
            sc -= self.g('t_unknown_w') * self.t_unknown(mp, ang)
        for dist, wgt in ((0.8, 1.0), (1.2, 0.5)):
            px, py = mp[0] + dist * math.cos(ang), mp[1] + dist * math.sin(ang)
            sc += wgt * self.tvis.get(self.t_key(px, py), 0)
            for t in self.traps:
                if t.get('frame') == 'map' and t.get('floor') == self.floor and math.hypot(t['x'] - px, t['y'] - py) < 0.5:
                    sc += self.g('t_bad') * 2
            for v in self.vwalls:
                if v.get('color') and v['epoch'] == self.epoch and math.hypot(v['x'] - px, v['y'] - py) < 0.5:
                    sc += self.g('t_bad') * 2
        return sc

    def t_junction(self, mp, d):
        """새 칸에 들어설 때 한 번: 열린 쪽이 2개 이상이면 갈림길 → 덜 가 본 쪽 (벽 따라가기가 갈 쪽보다 확실히 덜 갔을 때만)"""
        k = self.t_cell_now
        if k == self.t_checked:
            return False
        q = getattr(self, 't_quiet_from', None)
        if q is not None and math.hypot(self.odom[0] - q[0], self.odom[1] - q[1]) < 0.9:
            return False          # 갈림길로 막 들어섬 → 0.9 m 갈 때까지 다시 판단 안 함 (Trémaux 4층: 좁은 곳에서 연달아 바꿔 맴돎)
        self.t_checked = k
        s, r = self.scan, d['r']
        h = self.hand
        opn = max(self.g('t_open'), self.p['wall_lost'] + 0.25)
        cand = []                                      # (로봇 기준 각도, 이름)
        for rel, name in ((-90 * h, '손 쪽'), (0, '앞'), (90 * h, '반대쪽')):
            dist = sector(r, s.angle_min, s.angle_increment, rel - 12, rel + 12, s.range_min, s.range_max, 30)
            need = opn + 0.2 if rel == 0 else opn
            # 열림 = 그 끝에 벽이 보임 (3 m 안). 아무것도 안 보이는 쪽은 미로 밖 빈 땅일 수 있어 후보에서 뺌
            if dist is not None and need < dist < 3.0:
                cand.append((rel, name))
        if len(cand) < 2:
            return False
        default = cand[0]                              # 벽 따라가기 순서: 손 쪽 → 앞 → 반대쪽
        scores = {c: self.t_score(mp, mp[2] + math.radians(c[0])) for c in cand}
        best = min(cand, key=lambda c: (scores[c], cand.index(c)))
        if best == default or scores[default] - scores[best] < 1.0:
            return False
        self.go = {'yaw': self.gyaw + math.radians(best[0]), 'start': (self.odom[0], self.odom[1]),
                   't': self.now(), 'max': self.g('t_go')}
        self.get_logger().info('갈림길 (map %.2f, %.2f): %s → 덜 가 본 %s 쪽으로 (%s)'
                               % (mp[0], mp[1], default[1], best[1],
                                  ', '.join('%s %.1f' % (c[1], scores[c]) for c in cand)))
        self.set_state('GO', '')
        return True

    def do_go(self, d):
        p = self.p
        g = self.go
        if g is None:
            self.set_state('FOLLOW', '')
            return
        moved = math.hypot(self.odom[0] - g['start'][0], self.odom[1] - g['start'][1])
        err = math.atan2(math.sin(g['yaw'] - self.gyaw), math.cos(g['yaw'] - self.gyaw))
        if abs(err) > math.radians(15) and moved < 0.1:
            self.send(0, math.copysign(p['turn_speed'] * 0.7, err))
            if self.now() - g['t'] > 6.0:
                g['yaw'] = self.gyaw
            return
        if moved > g['max'] or d['front'] < p['front_stop'] or d['near'] < self.g('safety_dist'):
            self.go = None
            self.t_checked = self.t_cell_now
            self.t_quiet_from = (self.odom[0], self.odom[1])
            self.set_state('FOLLOW', '(갈림길 들어섬 %.1f m)' % moved)
            return
        self.send(p['forward_speed'], 1.5 * err)

    # ---------------- frontier 탐색 ----------------
    def mark_visited(self, mp):
        kx, ky = int(math.floor(mp[0] / 0.1)), int(math.floor(mp[1] / 0.1))
        if not hasattr(self, 'driven'):
            self.driven = set()
        for dx in (-1, 0, 1):                   # 실제로 바퀴가 지나간 칸 (5 분 규칙 · 갈 곳 없음 때도 안 지움)
            for dy in (-1, 0, 1):
                self.driven.add((self.epoch, kx + dx, ky + dy))
        for dx in range(-3, 4):
            for dy in range(-3, 4):
                if dx * dx + dy * dy <= 9:
                    self.visited.add((self.epoch, kx + dx, ky + dy))

    def explore(self, now, mp, d):
        p = self.p
        if self.route is None and now < getattr(self, 'newfloor_wait', -1e9):
            self.send(0.0, 0.0)               # 새 층 지도 기다리는 중 (1 초마다 다시 계획)
            return True
        need = self.route is None or now - self.plan_t > self.g('replan')
        # 막다른 곳 끝은 벽에 붙어 있어 0.2 m 안까지 못 들어감 → 다녀옴 기록이 안 돼 같은 곳을 또 고름 (SLAM 시험 17: 1층 2분 동안 넓이 그대로)
        # → 막다른 곳은 0.4 m 안이면 다녀옴 + 그 층에서 다시 안 고름
        tol = self.g('deadend_tol') if self.route is not None and self.route.get('kind') in ('deadend', 'edge_deadend') else self.g('goal_tol')
        if self.route is not None and math.hypot(mp[0] - self.route['goal'][0], mp[1] - self.route['goal'][1]) < tol:
            gx, gy = self.route['goal']
            for dx in range(-3, 4):
                for dy in range(-3, 4):
                    k_ = (self.epoch, int(math.floor(gx / 0.1)) + dx, int(math.floor(gy / 0.1)) + dy)
                    self.visited.add(k_)
                    if self.route.get('kind') in ('deadend', 'edge_deadend'):
                        self.banned.add(k_)
            need = True
        if need and self.floor >= 2 and now - self.epoch_t > 300.0 and getattr(self, 'hole_freed', None) != self.epoch:
            # 한 층에서 5 분 넘게 위층 경사로를 못 찾으면 구멍 원을 지움 (근처는 0.12 m/s 감속만 남김):
            # 경사로가 층마다 겹쳐 있으면 위층 경사로 입구가 올라온 구멍 바로 옆이라 원이 그 길을 막을 수 있음
            # (032742 4층: 지도 72 m² · 목표 171 개 · 15 분 동안 경사로 못 찾고 정체 종료)
            self.hole_freed = self.epoch
            hole = {(e, round(x_, 2), round(y_, 2)) for e, x_, y_ in getattr(self, 'ramp_hole', [])}
            n0 = len(getattr(self, 'nogo_c', []))
            # 구멍 원은 남김: 지우자 75 초 만에 구멍에 빠져 넘어짐 (040312 2층, 105°). 포기 목표 · 방문 기록만 지움
            self.banned = {k for k in self.banned if k[0] != self.epoch}
            self.visited = {k for k in self.visited if k[0] != self.epoch}
            self.get_logger().warn('%d층 5 분 넘게 위층 경사로 못 찾음 → 포기 목표 · 방문 기록 지우고 다시 (구멍 원 %d 개는 유지)'
                                   % (self.floor, len(hole)))
        if need:
            pts = [v['pts'] for v in self.vwalls if v['epoch'] == self.epoch and v.get('armed', True)] \
                + [disc_pts(x_, y_, rr) for e, x_, y_, rr in getattr(self, 'nogo_c', []) if e == self.epoch]
            self.planner.set_map(self.map_msg, np.concatenate(pts) if pts else None)
            self.planner.near_de = self.g('near_deadend')
            vis = {(kx, ky) for e, kx, ky in self.visited if e == self.epoch}
            ban = {(kx, ky) for e, kx, ky in self.banned if e == self.epoch}
            # 지도 넓이가 안 늘고 있으면 (같은 구역 벽 근처만 도는 중) 먼 frontier 를 먼저
            mm = self.map_msg
            area = float(np.count_nonzero(np.asarray(mm.data, dtype=np.int8) >= 0)) * mm.info.resolution ** 2
            ah = getattr(self, 'area_hist', None)
            if ah is None or ah[0] != self.epoch or area > ah[1] + self.g('stall_gain'):
                self.area_hist = ah = (self.epoch, area, now)
            stalled = now - ah[2] > self.g('stall_time')
            if stalled and not getattr(self, 'stall_logged', False):
                self.get_logger().warn('%d층 지도 넓이 %.1f m² 가 %.0f 초째 그대로 → 벽 근처 목표보다 아직 안 간 구역(frontier) 먼저'
                                       % (self.floor, area, now - ah[2]))
            self.stall_logged = stalled
            r = self.planner.plan(mp[0], mp[1], vis, ban, deadends=self.g('f1_deadend') and self.floor <= self.g('map_max_floor'),
                                  outside=self.floor >= self.g('outside_floor') and self.g('exit_goals'), edge=self.floor >= self.g('edge_floor'),
                                  wall_extra=self.g('stall_wall_extra') if stalled else 0.0)
            self.plan_epoch = self.epoch
            self.plan_t = now
            self.n_plans += 1
            if r is None and now - max(self.epoch_t, getattr(self, 'floor_start_t', -1e9)) < 20.0:
                # (층 번호는 경사로 오르는 중에 바뀌어 epoch_t 는 이미 50 초 전 → '새 층에서 출발' 시각 기준. 202142 · 202210 2층에서 안 먹힘)
                # 새 층에 막 올라왔을 때는 지도가 아직 거의 없어 목표가 안 나옴 → 벽 따라가기(25 초)로 넘어가지 말고 잠깐 기다렸다 다시 계획
                # (185129: 2 · 3 · 4층 도착 순간 모두 '갈 목표 없음' → 벽 따라가기, 4층에선 그대로 올라온 구멍으로 가서 CALM 75 초)
                self.no_goal_n = 0
                self.route = None
                self.newfloor_wait = now + 1.0
                if self.state != 'EXPLORE':
                    self.set_state('EXPLORE', '(새 층 지도 기다림)')
                self.send(0.0, 0.0)
                return True
            if r is None:
                self.route = None
                self.fallback_until = now + self.g('fallback_time')
                # 위층(출구 찾는 층)에서 갈 곳이 없으면 → 방문 기록 · 포기 목표를 지우고 처음부터 다시 돌기 (출구를 놓쳤을 수 있음)
                if self.floor >= self.g('exit_min_floor'):
                    self.no_goal_n = getattr(self, 'no_goal_n', 0) + 1
                    hole0 = {(e, round(x_, 2), round(y_, 2)) for e, x_, y_ in getattr(self, 'ramp_hole', [])}
                    nn1 = sum(1 for q in getattr(self, 'nogo_c', []) if q[0] == self.epoch and (q[0], round(q[1], 2), round(q[2], 2)) not in hole0)
                    if self.no_goal_n == 1 and nn1:
                        # 첫 번째부터 내리막 피할 원은 지움: 위층 경사로가 내리막 옆이면 원이 그 길을 막음
                        # (233456 3층: 원 30 개에 막혀 '갈 곳 없음' → 2번째에 지우자 100 초 만에 경사로 — 3층 630 s)
                        hole = {(e, round(x_, 2), round(y_, 2)) for e, x_, y_ in getattr(self, 'ramp_hole', [])}
                        self.nogo_c = [q for q in getattr(self, 'nogo_c', []) if q[0] != self.epoch or (q[0], round(q[1], 2), round(q[2], 2)) in hole]
                        self.fallback_until = now + 5.0
                        self.get_logger().warn('%d층 갈 곳 없음 → 내리막 피할 원 %d 개 먼저 지우고 5 초 뒤 다시 계획' % (self.floor, nn1))
                    if self.no_goal_n >= 2:
                        self.no_goal_n = 0
                        nv = sum(1 for e, _, _ in self.visited if e == self.epoch)
                        self.visited = {k for k in self.visited if k[0] != self.epoch}
                        self.banned = {k for k in self.banned if k[0] != self.epoch}
                        nn = sum(1 for q in getattr(self, 'nogo_c', []) if q[0] == self.epoch)
                        self.nogo_c = [q for q in getattr(self, 'nogo_c', []) if q[0] != self.epoch]   # 2번째엔 구멍 원도 지움
                        self.get_logger().warn('%d층 갈 곳 없음 2번 → 방문 기록 %d 칸 · 내리막 피할 원 %d 개 지우고 다시 돌기'
                                               % (self.floor, nv, nn))
                self.get_logger().warn('갈 목표 없음 (frontier · 벽 근처 안 간 곳 모두 없음/막힘) → %.0f 초 벽 따라가기'
                                       % self.g('fallback_time'))
                self.set_state('FOLLOW', '(계획 없음)')
                return False
            new_goal = self.route is None or math.hypot(r['goal'][0] - self.route['goal'][0],
                                                        r['goal'][1] - self.route['goal'][1]) > 0.3
            kept_ = False
            if new_goal and self.route is not None and self.route.get('epoch_') == self.epoch \
                    and getattr(self, 'keep_n', 0) < 2:
                # 두 목표를 번갈아 고름 (173117 3층: (-1.97, -4.66) ↔ (1.73, -1.46), 경로 13.6 → 5.1 → 5.6 m 를 오가며 어디에도 안 감)
                # → 새 목표가 지금 목표 남은 거리보다 확실히 가까울 때만 바꿈. 연달아 2 번까지만 버팀
                op = self.route['path']
                j0 = min(range(len(op)), key=lambda i: (op[i][0] - mp[0]) ** 2 + (op[i][1] - mp[1]) ** 2)
                rem = math.hypot(op[j0][0] - mp[0], op[j0][1] - mp[1]) + sum(
                    math.hypot(op[i + 1][0] - op[i][0], op[i + 1][1] - op[i][1]) for i in range(j0, len(op) - 1))
                og = self.route['goal']
                ok_old = (self.epoch, int(math.floor(og[0] / 0.1)), int(math.floor(og[1] / 0.1))) not in self.banned
                if ok_old and rem > 0.5 and r['cost'] > self.g('goal_keep') * rem:
                    kept_ = True
                    r = self.route                  # 지금 목표 · 경로 그대로 (아래 진행 확인은 지금 목표 기준)
                    r['cost'] = rem
                    new_goal = False
            self.keep_n = getattr(self, 'keep_n', 0) + 1 if kept_ else 0
            r['epoch_'] = self.epoch
            self.route = r
            if r.get('kind') == 'exit':
                self.last_exit_t = now
            if new_goal:
                self.prog = (r['cost'], now)
                self.get_logger().info('목표 (%s): map (%.2f, %.2f), 경로 %.1f m'
                                       % ({'frontier': 'frontier', 'deadend': '막다른 곳', 'edge_deadend': '테두리 쪽 막다른 곳 (출구 자리?)', 'exit': '바깥으로 뚫린 곳 (출구 후보)'}.get(r['kind'], '벽 근처 안 간 곳'),
                                          r['goal'][0], r['goal'][1], r['cost']))
            elif r['cost'] < self.prog[0] - 0.2:
                self.prog = (r['cost'], now)
            elif now - self.prog[1] > self.g('progress_time'):
                gx, gy = r['goal']
                for dx in range(-3, 4):
                    for dy in range(-3, 4):
                        self.banned.add((self.epoch, int(math.floor(gx / 0.1)) + dx, int(math.floor(gy / 0.1)) + dy))
                self.get_logger().warn('목표 (%.2f, %.2f) 에 %.0f 초 동안 못 가까워짐 → 포기'
                                       % (gx, gy, self.g('progress_time')))
                self.route = None
                self.plan_t = -1e9
                return True
        if self.state != 'EXPLORE':
            self.set_state('EXPLORE', '(지도에서 갈 곳 찾기)')
        # 경로 따라가기: 가장 가까운 경로 점 다음에서 lookahead 만큼 떨어진 점
        path = self.route['path']
        i0 = min(range(len(path)), key=lambda i: (path[i][0] - mp[0]) ** 2 + (path[i][1] - mp[1]) ** 2)
        tx, ty = path[-1]
        for x, y in path[i0:]:
            if math.hypot(x - mp[0], y - mp[1]) >= self.g('lookahead'):
                tx, ty = x, y
                break
        err = math.atan2(math.sin(math.atan2(ty - mp[1], tx - mp[0]) - mp[2]),
                         math.cos(math.atan2(ty - mp[1], tx - mp[0]) - mp[2]))
        if abs(err) > math.radians(50) and self.tilt > 3.0:
            # 비탈 가장자리에서 제자리 회전 → 옆으로 넘어짐 (230811: 3층 내리막 옆에서 돌다 64.8° 까지 기울고 방향 130° 틀어짐)
            # → 돌지 말고 오르막 쪽(평지 쪽)으로 천천히 나간 뒤 돎
            v, w = 0.06 * (1.0 if math.cos(self.uphill) > 0 else -1.0), 0.0
        elif abs(err) > math.radians(50):
            v, w = 0.0, math.copysign(self.g('explore_turn'), err)
        else:
            base = p['forward_speed']
            if self.floor >= self.g('fast_floor') and self.tilt < 2.0 and d['front'] > 0.6:
                base = self.g('fast_speed')          # 출구 찾는 층 평지: 빠르게 (비탈 · 앞이 가까우면 원래 속도)
                if self.floor <= 1 and d['front'] > 0.9:
                    base = self.g('f1_fast_speed')   # 1층: 내리막 없음 · 가장 오래 걸리는 층 (평균 0.17 m/s, 67 m) → 더 빠르게
            if self.floor >= 2 and self.tilt < 2.0 and d['front'] > 0.6 and getattr(self, 'driven', None):
                # 이미 지나간 칸으로만 가는 길 = 바닥이 있는 게 확인된 길 → 빠르게
                ahead, ok_, L_ = [], True, 0.0
                for i in range(i0, len(path) - 1):
                    L_ += math.hypot(path[i + 1][0] - path[i][0], path[i + 1][1] - path[i][1])
                    if (self.epoch, int(math.floor(path[i + 1][0] / 0.1)), int(math.floor(path[i + 1][1] / 0.1))) not in self.driven:
                        ok_ = False
                        break
                    if L_ > 1.2:
                        break
                if ok_ and L_ > 1.2:
                    base = max(base, self.g('driven_speed'))
            if self.floor >= 2 and mp is not None and (
                    any(e == self.epoch and math.hypot(x - mp[0], y - mp[1]) < r + 1.0 for e, x, y, r in getattr(self, 'nogo_c', []))
                    or any(e == self.epoch and math.hypot(x - mp[0], y - mp[1]) < 1.1 for e, x, y in getattr(self, 'ramp_hole', []))
                    or any(e == self.epoch and math.hypot(x - mp[0], y - mp[1]) < 1.5 for e, x, y in getattr(self, 'pits', []))):
                # 구멍 · 내리막 근처는 천천히: 0.30 m/s 로 가장자리에 닿으면 기울기 6° 를 알아챌 때 이미 앞바퀴가 넘어감
                # (031949 3층: 6.6° 에서 물러나기 시작 1 초 뒤 39°, 결국 걸려 180 s 헛돎)
                base = min(base, 0.12)
            v = base * max(0.3, 1 - abs(err) / math.radians(50))
            w = max(-1.2, min(1.2, 2.0 * err))
        if d['near'] < self.g('safety_dist'):
            if abs(d['near_ang']) < math.radians(45):
                v, w = 0.0, -math.copysign(p['turn_speed'] * 0.8, d['near_ang'] or 1.0)
            else:
                v *= 0.5
                w += -math.copysign(0.5, d['near_ang'])
        self.track_stuck(v, d)
        self.send(v, w)
        return True

    # ---------------- 초록(출구)으로 가기 ----------------
    def go_goal(self, now, mp, d):
        _, gx, gy = self.goal
        dx, dy = gx - mp[0], gy - mp[1]
        dist = math.hypot(dx, dy)
        if self.state != 'GOAL':
            self.goal_since = now
            self.goal_best = (dist, now)
            self.set_state('GOAL', '(초록까지 %.2f m)' % dist)
        gb = getattr(self, 'goal_best', None) or (dist, now)
        if dist < gb[0] - 0.03:
            self.goal_best = gb = (dist, now)
        # 도착: 중심 0.10 m 안, 또는 0.45 m 안에서 앞이 막혔거나 5 초째 더 못 가까워짐
        # (004503 5층: 초록 0.30 m 앞에서 60 초 맴돌다 포기 — 막힌 출구 앞 초록은 중심 추정이 벽 쪽에 걸려 0.10 m 까지 못 감.
        #  초록 크기 0.4~1.6 m 라 0.45 m 안이면 이미 초록 위)
        reached = dist < self.g('goal_reach') or \
            (dist < 0.45 and (d['front'] < 0.25 or now - gb[1] > 5.0))
        if reached:
            # 초록은 출구 칸 표시일 뿐, 심판의 출구 지점은 그 너머(테두리 틈)일 수 있음 (시험 월드 225942: 초록에서 멈춰 심판 탈출 판정 안 남)
            # → 초록에 닿으면 멈추지 않고 지도 탐색으로 바깥 경계(출구 후보)를 찾아 틈을 지나간 뒤 탈출 판정으로 멈춤
            if getattr(self, 'green_t', None) is None:
                # 제출 기록 기준: 초록(출구) 바닥 첫 도착 시간 (출구가 막혀 있어도 여기서 잼)
                self.green_t = now - self.t0
                self.green_wall = now
                self.get_logger().warn('★ 초록(출구) 도착: %d층 — 출발 후 %.1f 초 (sim) [제출 기록]' % (self.floor, self.green_t))
            self.get_logger().warn('초록 바닥 도착 → 멈추지 않고 바깥으로 뚫린 곳을 찾아 나감 (25 초 안에 못 나가면 출구 막힘으로 보고 멈춤)')
            self.goal_bad.append(self.goal)
            self.goal = None
            self.last_exit_t = now
            self.route = None
            self.plan_t = -1e9
            self.set_state('EXPLORE', '(초록 지나 바깥으로)')
            return False
        if self.tilt > 4.0:
            # 초록으로 가다 기울면 → 그 초록은 내리막 · 구멍 쪽 (진짜 출구 바닥은 평지)
            self.get_logger().warn('초록으로 가다 기울어짐 %.1f° → 이 초록은 버림' % self.tilt)
            self.goal_bad.append(self.goal)
            self.goal = None
            self.set_state('FOLLOW', '(초록 버림: 기울어짐)')
            return False
        if now - self.goal_since > self.g('goal_timeout'):
            self.get_logger().warn('초록까지 못 감 (%.0f 초) → 포기하고 벽 따라가기' % self.g('goal_timeout'))
            self.goal_bad.append(self.goal)
            self.goal = None
            self.set_state('FOLLOW', '(초록 포기)')
            return False
        err = math.atan2(math.sin(math.atan2(dy, dx) - mp[2]), math.cos(math.atan2(dy, dx) - mp[2]))
        if abs(err) > math.radians(25):
            self.send(0, math.copysign(self.p['turn_speed'] * 0.6, err))
            return True
        v = min(self.p['forward_speed'], 0.05 + 0.5 * dist)
        w = 1.5 * err
        if d['near'] < 0.13 and abs(d['near_ang']) < math.radians(40):     # 정면에 바로 벽 → 살짝 비켜 감
            v, w = 0.0, -math.copysign(0.8, d['near_ang'])
        self.send(v, max(-1.0, min(1.0, w)))
        return True

    # ---------------- 옆길 둘러보기 (카메라) ----------------
    def want_look(self, mp, d):
        self.other_hist.append(d['other'])
        # 1층은 맨 위층이 아님(1층 밖에서 출발, 출구는 맨 위층) → 바닥 색을 볼 필요 없음
        if not self.g('look') or self.floor < self.g('look_from_floor') or mp is None or self.tilt > 3.0 \
                or len(self.other_hist) < 10:
            return False
        was_closed = min(list(self.other_hist)[:5]) < 0.8
        if not (was_closed and d['other'] > self.g('look_open') and d['front'] > self.p['front_stop'] * 1.5):
            return False
        c = self.g('look_cell')
        key = (self.epoch, int(math.floor(mp[0] / c)), int(math.floor(mp[1] / c)))
        if key in self.looked:
            return False
        self.looked.add(key)
        return True

    def do_spin(self, now):
        """꼭대기 층 도착 직후 제자리 한 바퀴: 카메라로 사방의 초록(출구) 바닥을 먼저 봄
        (5층 초록까지 21~122 초 걸린 판은 처음 간 쪽에 출구가 있었고, 185129 · 185926 은 반대쪽으로 가서 7~12 분 못 찾음)"""
        sp_ = getattr(self, 'spin_pending', None)
        if self.state != 'SPIN':
            if sp_ is None or now - sp_ > 8.0:
                return False
            if self.floor is None or self.floor < self.g('spin_floor') or self.tilt > 2.0:
                return False
            self.spin_pending = None
            self.spin = {'t0': now, 'last': self.gyaw, 'acc': 0.0}
            self.set_state('SPIN', '(꼭대기 층 도착 → 제자리 한 바퀴 돌며 카메라로 초록 찾기)')
        sp = self.spin
        dy = math.atan2(math.sin(self.gyaw - sp['last']), math.cos(self.gyaw - sp['last']))
        sp['acc'] += abs(dy)
        sp['last'] = self.gyaw
        if sp['acc'] < 2 * math.pi and now - sp['t0'] < self.g('spin_time') and self.tilt < 3.0:
            self.send(0.0, 0.6)
            return True
        self.get_logger().info('한 바퀴 둘러보기 끝 (%.0f°, %.1f 초)' % (math.degrees(sp['acc']), now - sp['t0']))
        self.set_state('FOLLOW', '(한 바퀴 둘러보기 끝)')
        return False

    def do_look(self, now):
        ang = math.radians(self.g('look_angle'))
        sp = self.p['turn_speed'] * 0.8
        if self.look is not None and now - self.look[3] > 6.0:       # 경사로 등으로 끊겼던 둘러보기 → 새로
            self.look = None
        if self.look is None:
            self.look = ['out', self.gyaw, self.hand, now]       # 반대쪽 = hand 방향 회전 (TURN 과 같은 쪽)
            self.set_state('LOOK', '(반대쪽 옆길 열림 → 카메라로 둘러보기)')
        stage, yaw0, hd, t0 = self.look
        turned = abs(math.atan2(math.sin(self.gyaw - yaw0), math.cos(self.gyaw - yaw0)))
        if stage == 'out':
            if turned < ang and now - t0 < 4.0:
                self.send(0, hd * sp)
                return True
            self.look = ['hold', yaw0, hd, now]
        if stage == 'hold' or self.look[0] == 'hold':
            if now - self.look[3] < 0.5:
                self.send(0, 0)
                return True
            self.look = ['back', yaw0, hd, now]
        if self.look[0] == 'back':
            if turned > math.radians(8) and now - self.look[3] < 4.0:
                self.send(0, -hd * sp)
                return True
        self.look = None
        self.other_hist.clear()
        self.set_state('FOLLOW', '(둘러보기 끝)')
        return False

    def slipping(self, now):
        """바퀴 헛돎: 바퀴 속도는 있는데 LiDAR 앞 · 뒤 거리가 1 초 동안 2 cm 도 안 변함 (예전 판: 걸린 채 odom 만 20 m) → 비탈 높이 적분에서 뺌"""
        s_ = self.scan
        a_ = np.asarray(s_.ranges, dtype=float)
        f = sector(a_, s_.angle_min, s_.angle_increment, -15, 15, s_.range_min, s_.range_max, 30)
        b = sector(a_, s_.angle_min, s_.angle_increment, 165, 195, s_.range_min, s_.range_max, 30)
        self.mv_hist = [h for h in getattr(self, 'mv_hist', []) if now - h[0] <= 1.0] + [(now, f, b)]
        h0 = self.mv_hist[0]
        if now - h0[0] < 0.8 or abs(self.odom_v) < 0.04:
            return False
        ch = [abs(n - o) for n, o in ((f, h0[1]), (b, h0[2])) if n is not None and o is not None]
        return bool(ch) and max(ch) < 0.02

    def check_escape(self, now, mp):
        """위층에서 미로 밖으로 나왔는지: SLAM 지도(8방향 중 exit_open_rng 안 벽 ≤ 2) + 스캔(16 부채꼴 중 2.5 m 안 물체 ≤ 3)
        둘 다 1.5 초 이어지면 탈출로 보고 멈춤 (위층 바깥은 낭떠러지일 수 있음). 스캔 빠짐(부채꼴 통째 없음)만으론 판정 안 함"""
        gw = getattr(self, 'green_wall', None)
        if gw is not None and now - gw > 25.0 and self.state != 'DONE':
            self.send(0, 0)
            self.set_state('DONE', '(초록 도착 뒤 25 초 안에 못 나감 — 출구 막힘으로 보고 멈춤, 기록 %.1f 초)' % self.green_t)
            return True
        if self.floor < self.g('outside_floor') or mp is None or self.planner.grid is None \
                or getattr(self, 'plan_epoch', None) != self.epoch or self.state in ('RAMP', 'BACKOFF', 'CALM', 'SETTLE', 'WAIT') \
                or now - self.epoch_t < 30.0:      # 층 막 도착: 지도가 작아 '벽 없음' 으로 보일 수 있음 (저장 지도 2층에서 확인)
            self.esc_since = None
            return False
        pl = self.planner
        r, c = pl.to_cell(mp[0], mp[1])
        H, W = pl.grid.shape
        if not (0 <= r < H and 0 <= c < W):
            self.esc_since = None
            return False
        old = pl.enc_rng
        pl.enc_rng = self.g('exit_open_rng')
        hits = pl.enclosed(r, c)
        pl.enc_rng = old
        s_ = self.scan
        a_ = np.asarray(s_.ranges, dtype=float)
        near, valid = 0, 0
        for k in range(16):
            v = sector(a_, s_.angle_min, s_.angle_increment, k * 22.5, k * 22.5 + 22, s_.range_min, s_.range_max, 10)
            if v is not None:
                valid += 1
                near += v < 2.5
        out = hits <= 2 and near <= 3 and valid >= 6
        # 출구 틈을 막 지남: 최근 30 초 안에 출구 후보로 갔고, 앞(±45°) 1.5 m · 좌우(60~120°) 1.0 m 안에 아무것도 없음
        # (바깥이 낭떠러지면 LiDAR 에 아무것도 안 잡혀 위 조건의 valid ≥ 6 이 안 됨 — 시험 월드에서 확인)
        cross = False
        if now - getattr(self, 'last_exit_t', -1e9) < 30.0:
            fr = sector(a_, s_.angle_min, s_.angle_increment, -45, 45, s_.range_min, s_.range_max, 10)
            lf = sector(a_, s_.angle_min, s_.angle_increment, 60, 120, s_.range_min, s_.range_max, 10)
            rt = sector(a_, s_.angle_min, s_.angle_increment, 240, 300, s_.range_min, s_.range_max, 10)
            # 좌우는 0.6 m: 출구 틈 바로 밖에서도 테두리 벽 끝이 옆 0.5 m 쯤에 보임 (시험 월드 225256: 1.0 m 로는 판정 못 하고 되돌아감)
            cross = (fr is None or fr > 1.5) and (lf is None or lf > 0.6) and (rt is None or rt > 0.6)
            # 출구 후보 목표에 0.4 m 안으로 닿았고 앞이 비었으면 그것만으로도 (바깥 경계 = 틈 바로 밖)
            rt_ = self.route
            if rt_ is not None and rt_.get('kind') == 'exit' and (fr is None or fr > 1.5) \
                    and math.hypot(mp[0] - rt_['goal'][0], mp[1] - rt_['goal'][1]) < 0.4:
                cross = True
        out = out or cross
        if not out:
            self.esc_since = None
            return False
        self.esc_since = getattr(self, "esc_since", None) or now
        if now - self.esc_since < (0.5 if cross else 1.5):
            return False
        self.escape_t = now - self.t0
        self.send(0, 0)
        self.get_logger().warn('탈출 추정: %d층 미로 밖으로 나옴 (지도 벽 방향 %d/8, 2.5 m 안 물체 부채꼴 %d/%d) — 출발 후 %.1f 초 (sim) → 멈춤'
                               % (self.floor, hits, near, valid, self.escape_t))
        self.set_state('DONE', '(%d층 미로 밖으로 나옴 — 탈출 추정, %.1f 초)' % (self.floor, self.escape_t))
        return True

    def publish_status(self):
        self.status_pub.publish(String(data=json.dumps({
            'state': self.state, 'hand': 'right' if self.hand > 0 else 'left', 'floor': self.floor,
            'sim_t': None if self.t0 is None else round(self.now() - self.t0, 1),   # 출발부터 시뮬레이션 시간 (초록 green_t 와 같은 기준)
            'tilt_deg': round(self.tilt, 1), 'slope_deg': round(self.slope, 1), 'traps_known': len(self.traps),
            'vwalls': sum(1 for v in self.vwalls if v['epoch'] == self.epoch), 'floor_loops': self.floor_loops,
            'red': sum(1 for v in self.vwalls if v.get('color') and v['epoch'] == self.epoch),
            'goal': None if self.goal is None else [round(self.goal[1], 2), round(self.goal[2], 2)],
            'looks': len(self.looked), 'plans': self.n_plans, 'escape_t': getattr(self, 'escape_t', None), 'green_t': getattr(self, 'green_t', None),
            'target': None if self.route is None else [self.route['kind'], round(self.route['goal'][0], 2), round(self.route['goal'][1], 2)], 'n_backoff': self.n_backoff, 'n_stuck': self.n_stuck,
            'away': None if (self.last_wall is None or self.odom is None) else
            round(math.hypot(self.odom[0] - self.last_wall[0], self.odom[1] - self.last_wall[1]), 2),
            'params': {k: round(v, 2) for k, v in self.p.items()},
            'dist': {k: round(v, 2) for k, v in self.last_d.items() if isinstance(v, float)}}, ensure_ascii=False)))

    def stop(self):
        self.send(0, 0)


def _interrupt(signum, frame):
    raise KeyboardInterrupt


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, _interrupt)        # Ctrl+C · kill 둘 다 멈춤 명령을 보내고 끝나게
    signal.signal(signal.SIGTERM, _interrupt)
    node = Explorer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
