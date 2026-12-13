"""2D 빠른 시험기: 무작위 미로 + 미로 밖 출발 + Lv4 와 같은 LiDAR 잡음/빠짐 + odom 보정 오차. /clock 을 빠르게 돌림
    python3 sim2d.py <seed> <rows> <cols> <cell> <time_limit_s> [speedup]
"""
import math, random, sys, time
import rclpy
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan, Imu
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist, TransformStamped
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster
sys.path.insert(0, '/home/kumoh/ros2_ws/src/tb3_maze/tools')
from make_maze import random_maze

seed, R, C, CELL, LIMIT = int(sys.argv[1]), int(sys.argv[2]), int(sys.argv[3]), float(sys.argv[4]), float(sys.argv[5])
SPEED = float(sys.argv[6]) if len(sys.argv) > 6 else 4.0
DEBUG = len(sys.argv) > 7
_, _, h, v, _, _ = random_maze(R, C, seed)
rnd = random.Random(seed + 100)
ent = rnd.randrange(R)
import os
if not os.environ.get("NOENT"): v[ent][0] = False
import os
BRAID = int(os.environ.get('BRAID', '0'))           # 안쪽 벽을 이만큼 무작위로 빼서 고리 만들기
for _ in range(BRAID):
    if rnd.random() < 0.5:
        r_, c_ = rnd.randrange(1, R), rnd.randrange(C); h[r_][c_] = False
    else:
        r_, c_ = rnd.randrange(R), rnd.randrange(1, C); v[r_][c_] = False
ex_row = [r for r in range(R) if not v[r][C]][0]   # 오른쪽 테두리 출구
if os.environ.get('NOENT'): v[ex_row][C] = True   # 시험: 출구도 막음 → 바깥 둘레만 돎
segs = []
for r in range(R + 1):
    for c in range(C):
        if h[r][c]:
            segs.append(((c * CELL, -r * CELL), ((c + 1) * CELL, -r * CELL)))
for r in range(R):
    for c in range(C + 1):
        if v[r][c]:
            segs.append(((c * CELL, -r * CELL), (c * CELL, -(r + 1) * CELL)))
EXIT = (C * CELL + 0.3, -(ex_row + 0.5) * CELL)
if os.environ.get('NOENT'): EXIT = (1e6, 1e6)

def cast(x, y, a, rmax=3.5):
    best = math.inf; dx, dy = math.cos(a), math.sin(a)
    for (x1, y1), (x2, y2) in segs:
        exx, eyy = x2 - x1, y2 - y1; den = dx * eyy - dy * exx
        if abs(den) < 1e-12: continue
        t = ((x1 - x) * eyy - (y1 - y) * exx) / den; u = ((x1 - x) * dy - (y1 - y) * dx) / den
        if t > 0 and -1e-9 <= u <= 1 + 1e-9: best = min(best, t)
    return best if best <= rmax else math.inf

def seg_dist(px, py, a, b):
    (x1, y1), (x2, y2) = a, b; ex, ey = x2 - x1, y2 - y1
    t = max(0, min(1, ((px - x1) * ex + (py - y1) * ey) / (ex * ex + ey * ey)))
    return math.hypot(px - x1 - t * ex, py - y1 - t * ey)

class Sim(Node):
    def __init__(s):
        super().__init__('sim2d')
        s.clock_pub = s.create_publisher(Clock, '/clock', 10)
        s.scan_pub = s.create_publisher(LaserScan, '/scan', 10)
        s.odom_pub = s.create_publisher(Odometry, '/odom', 10)
        s.imu_pub = s.create_publisher(Imu, '/imu', 10)
        s.create_subscription(Twist, '/cmd_vel', s.on_cmd, 10)
        s.tb = TransformBroadcaster(s)
        st = StaticTransformBroadcaster(s)
        a = TransformStamped(); a.header.frame_id = 'base_footprint'; a.child_frame_id = 'base_link'; a.transform.rotation.w = 1.0
        b = TransformStamped(); b.header.frame_id = 'base_link'; b.child_frame_id = 'base_scan'; b.transform.translation.z = 0.17; b.transform.rotation.w = 1.0
        mo = TransformStamped(); mo.header.frame_id = 'map'; mo.child_frame_id = 'odom'; mo.transform.rotation.w = 1.0
        s.mo = mo
        st.sendTransform([a, b])
        s.x, s.y, s.th = -1.0, -(ent + 0.5) * CELL + rnd.uniform(-0.3, 0.3), rnd.uniform(-0.6, 0.6)   # 미로 밖 왼쪽
        s.ox = s.oy = s.oth = 0.0
        s.v = s.w = 0.0; s.t = 0.0; s.k = 0; s.coll = 0; s.last_coll = -9; s.done = False; s.maxv = 0
    def on_cmd(s, m):
        s.v, s.w = m.linear.x, m.angular.z; s.maxv = max(s.maxv, abs(s.v))
    def step(s, dt=0.01):
        s.t += dt
        nth = s.th + s.w * dt; nx = s.x + s.v * math.cos(nth) * dt; ny = s.y + s.v * math.sin(nth) * dt
        dmin_new = min(seg_dist(nx, ny, a, b) for a, b in segs)
        dmin_cur = min(seg_dist(s.x, s.y, a, b) for a, b in segs)
        if dmin_new > 0.10 or dmin_new > dmin_cur:     # 벽에서 멀어지는 움직임은 허용 (미끄러짐 흉내)
            s.x, s.y = nx, ny
        else:
            s.blocked = getattr(s, 'blocked', 0) + 1
        if DEBUG and s.k % 1000 == 0:
            print('t=%.0f pos=(%.2f,%.2f) th=%.0f v=%.2f w=%.2f wall=%.3f blocked=%d' % (s.t, s.x, s.y, math.degrees(s.th), s.v, s.w, dmin_cur, getattr(s,'blocked',0)), flush=True)
        s.th = nth
        s.oth += s.w * dt * 1.016; s.ox += s.v * 1.008 * math.cos(s.oth) * dt; s.oy += s.v * 1.008 * math.sin(s.oth) * dt
        sec = int(s.t); ns = int((s.t - sec) * 1e9)
        stamp = rclpy.time.Time(seconds=sec, nanoseconds=ns).to_msg()
        c = Clock(); c.clock = stamp; s.clock_pub.publish(c)
        s.k += 1
        if s.k % 2 == 0:
            tf = TransformStamped(); tf.header.stamp = stamp; tf.header.frame_id = 'odom'; tf.child_frame_id = 'base_footprint'
            tf.transform.translation.x = s.ox; tf.transform.translation.y = s.oy
            tf.transform.rotation.z = math.sin(s.oth / 2); tf.transform.rotation.w = math.cos(s.oth / 2)
            s.mo.header.stamp = stamp; s.tb.sendTransform([tf, s.mo])   # map 좌표 = odom (SLAM 대신)
            o = Odometry(); o.header.stamp = stamp; o.pose.pose.position.x = s.ox; o.pose.pose.position.y = s.oy
            o.pose.pose.orientation = tf.transform.rotation; o.twist.twist.linear.x = s.v; o.twist.twist.angular.z = s.w; s.odom_pub.publish(o)
            im = Imu(); im.header.stamp = stamp; im.orientation.w = 1.0; s.imu_pub.publish(im)
        if s.k % 20 == 0:
            sc = LaserScan(); sc.header.stamp = stamp; sc.header.frame_id = 'base_scan'
            sc.angle_min = 0.0; sc.angle_increment = 2 * math.pi / 360; sc.angle_max = sc.angle_increment * 359
            sc.range_min = 0.12; sc.range_max = 3.5
            r = [cast(s.x, s.y, s.th + i * sc.angle_increment) for i in range(360)]
            dmin = min([x for x in r if x < math.inf] or [9])
            if dmin < 0.15 and s.t - s.last_coll > 1.0: s.coll += 1; s.last_coll = s.t
            r = [x + random.gauss(0, 0.03) if x < math.inf else x for x in r]
            r = [math.inf if random.random() < 0.02 else x for x in r]
            if random.random() < 0.01:
                st0 = random.randrange(360)
                for q in range(random.randint(10, 40)): r[(st0 + q) % 360] = math.inf
            sc.ranges = r; s.scan_pub.publish(sc)
        if math.hypot(s.x - EXIT[0], s.y - EXIT[1]) < 0.35: s.done = True

rclpy.init(); sim = Sim()
wall0 = time.time()
while rclpy.ok() and sim.t < LIMIT and not sim.done:
    target = (time.time() - wall0) * SPEED
    while sim.t < target and not sim.done and sim.t < LIMIT:
        sim.step()
    rclpy.spin_once(sim, timeout_sec=0.002)
print('RESULT seed=%d %dx%d cell=%.2f 결과=%s 시간=%.0fs 충돌의심=%d 최대속도=%.2f'
      % (seed, R, C, CELL, '탈출' if sim.done else '실패', sim.t, sim.coll, sim.maxv), flush=True)
