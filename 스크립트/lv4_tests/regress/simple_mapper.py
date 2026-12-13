# 2D 시험용 간이 지도: /scan + tf(map→base_footprint) → /map (log-odds, 0.05 m, 2 Hz). 실제 주행은 cartographer 가 만듦
import math, numpy as np, rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid
import tf2_ros
RES, OX, OY, N = 0.05, -8.0, -8.0, 480
class M(Node):
    def __init__(s):
        super().__init__('simple_mapper')
        s.L = np.zeros((N, N), dtype=np.float32)
        s.buf = tf2_ros.Buffer(); s.lis = tf2_ros.TransformListener(s.buf, s)
        s.create_subscription(LaserScan, '/scan', s.on_scan, qos_profile_sensor_data)
        s.pub = s.create_publisher(OccupancyGrid, '/map', 1)
        s.create_timer(0.5, s.publish); s.last = 0
    def on_scan(s, m):
        try: tf = s.buf.lookup_transform('map', 'base_footprint', Time())
        except Exception: return
        t = tf.transform; q = t.rotation
        x, y = t.translation.x, t.translation.y
        th = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        r = np.asarray(m.ranges, dtype=float)
        a = th + m.angle_min + np.arange(len(r)) * m.angle_increment
        hit = np.isfinite(r) & (r < m.range_max * 0.99) & (r > m.range_min)
        rr = np.where(np.isfinite(r), np.minimum(r, m.range_max), m.range_max)
        rr = np.where(np.isfinite(r), rr, 0.0)                # inf(빠진 값)는 안 씀
        ks = np.arange(0, m.range_max, RES)
        D = ks[None, :]; ok = D < (rr[:, None] - RES)
        fx = x + D * np.cos(a)[:, None]; fy = y + D * np.sin(a)[:, None]
        ci = ((fx[ok] - OX) / RES).astype(int); ri = ((fy[ok] - OY) / RES).astype(int)
        v = (ci >= 0) & (ci < N) & (ri >= 0) & (ri < N)
        np.add.at(s.L, (ri[v], ci[v]), -0.4)
        hx = x + rr[hit] * np.cos(a[hit]); hy = y + rr[hit] * np.sin(a[hit])
        ci = ((hx - OX) / RES).astype(int); ri = ((hy - OY) / RES).astype(int)
        v = (ci >= 0) & (ci < N) & (ri >= 0) & (ri < N)
        np.add.at(s.L, (ri[v], ci[v]), 0.9)
        np.clip(s.L, -4, 4, out=s.L)
    def publish(s):
        g = OccupancyGrid(); g.header.frame_id = 'map'; g.header.stamp = s.get_clock().now().to_msg()
        g.info.resolution = RES; g.info.width = N; g.info.height = N
        g.info.origin.position.x = OX; g.info.origin.position.y = OY; g.info.origin.orientation.w = 1.0
        d = np.full(s.L.shape, -1, dtype=np.int8)
        d[s.L < -0.5] = 0; d[s.L > 0.8] = 100
        g.data = d.flatten().tolist(); s.pub.publish(g)
rclpy.init(); n = M()
try: rclpy.spin(n)
except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException): pass
