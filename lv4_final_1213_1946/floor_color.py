"""레벨 4: 앞 카메라 아래쪽(바닥)에서 빨강(함정) · 초록(출구 표시) 찾기

- 카메라(/camera/image_raw, burger_cam 광각) 화면에서 수평선 아래(바닥)만 봄
- 픽셀마다 '바닥 위 어느 점인지'(로봇 기준 x, y)를 미리 계산해 두고, 색이 맞는 픽셀을 바닥 점으로 바꿈
  · burger_cam 렌즈: r = c1·f·tan(θ/c2), 화면 가로 끝 = hfov/2 (scale_to_hfov)
- 바닥 점을 지도(map) 좌표 0.1 m 칸으로 묶어 덩어리로 만들고, 여러 장에서 같은 곳에 보이면 '확정'
- 확정된 표시를 /color_marks (JSON, 래치) 로 알림. 층이 바뀌거나 함정에 걸리면 지도 좌표가 바뀌므로 비움
- 로봇이 기울어 있을 땐(경사로 · 흔들림) 바닥 계산이 틀리므로 안 봄

OpenCV 없이 numpy 만 씀 (이 PC 의 numpy 2.x 와 cv2/cv_bridge 가 충돌).
"""
import json
import math
import os
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image, Imu
from std_msgs.msg import Int32, String
import tf2_ros


class FloorColor(Node):
    def __init__(self):
        super().__init__('floor_color')
        P = self.declare_parameter
        P('image_topic', '/camera/image_raw')
        P('cam_height', 0.103)      # 바닥에서 카메라까지 (m)
        P('cam_x', 0.076)           # base_footprint 에서 카메라까지 앞쪽 거리 (m)
        P('hfov', 3.183)            # burger_cam 가로 화각 (rad)
        P('lens_c2', 4.0)           # 렌즈 식 r ∝ tan(θ/c2)
        P('max_range', 1.6)         # 이보다 먼 바닥은 안 씀 (멀수록 위치 오차 큼)
        P('min_range', 0.12)
        P('rate', 5.0)              # 1초에 몇 장 처리
        P('min_pixels', 20)         # 덩어리 하나로 인정할 최소 픽셀 수
        P('confirm', 3)             # 이만큼 다른 장에서 보이면 확정
        P('merge_dist', 0.45)       # 같은 표시로 볼 거리 (m)
        P('tilt_max', 4.0)          # 이보다 기울면 안 봄 (deg)
        P('save_dir', '')           # 확정될 때 화면 저장 (비우면 안 함)
        P('edge_dump', True)        # 기울기가 5° 를 넘는 순간 직전 2 초 화면을 save_dir/edge 에 저장 (낭떠러지 모양 보려고)
        P('map_frame', 'map')
        P('base_frame', 'base_footprint')
        g = lambda n: self.get_parameter(n).value
        self.g = g

        self.tf_buf = tf2_ros.Buffer()
        self.tf_lis = tf2_ros.TransformListener(self.tf_buf, self)
        lat = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(String, '/color_marks', lat)
        self.create_subscription(Image, g('image_topic'), self.on_image, qos_profile_sensor_data)
        self.create_subscription(Imu, '/imu', self.on_imu, qos_profile_sensor_data)
        self.create_subscription(Int32, '/floor', self.on_floor, lat)
        self.create_subscription(String, '/trap_event', self.on_trap, 10)

        self.tilt = 0.0
        self.floor = 1
        self.visit = 0
        self.marks = []             # {'color','x','y','size','n','first','last'}
        self.lut = None             # (h, w) → (gx, gy, valid)
        self.last_t = 0.0
        self.frames = 0
        self.publish()
        self.get_logger().info('바닥 색 찾기 시작: %s (빨강 = 함정, 초록 = 출구 표시)' % g('image_topic'))

    # ---------- 입력 ----------
    def on_imu(self, m):
        q = m.orientation
        upz = 1 - 2 * (q.x * q.x + q.y * q.y)
        self.tilt = math.degrees(math.acos(max(-1.0, min(1.0, upz))))

    def on_floor(self, m):
        if m.data != self.floor:
            self.reset('층 %d → %d' % (self.floor, m.data))
        self.floor = m.data

    def on_trap(self, m):
        self.reset('함정에 걸림')

    def reset(self, why):
        self.visit += 1
        if self.marks:
            self.get_logger().info('표시 기억 비움 (%s): 지도 좌표가 새로 시작됨' % why)
        self.marks = []
        self.publish()

    # ---------- 픽셀 → 바닥 ----------
    def build_lut(self, h, w):
        """각 픽셀이 바라보는 바닥 점 (로봇 기준 x 앞, y 왼쪽). 바닥에 안 닿으면 valid=False"""
        cx, cy = (w - 1) / 2.0, (h - 1) / 2.0
        u, v = np.meshgrid(np.arange(w, dtype=float), np.arange(h, dtype=float))
        du, dv = u - cx, v - cy                               # dv > 0 = 화면 아래
        r = np.hypot(du, dv)
        rn = r / (w / 2.0)
        c2 = self.g('lens_c2')
        theta = c2 * np.arctan(rn * math.tan(self.g('hfov') / 2.0 / c2))   # 광축과 이루는 각
        with np.errstate(invalid='ignore', divide='ignore'):
            ca, sa = np.where(r > 0, du / r, 0.0), np.where(r > 0, dv / r, 0.0)
        # 카메라 좌표: 앞 = cos θ, 왼쪽 = -sin θ · ca, 위 = -sin θ · sa
        fwd = np.cos(theta)
        left = -np.sin(theta) * ca
        down = np.sin(theta) * sa
        H = self.g('cam_height')
        with np.errstate(invalid='ignore', divide='ignore'):
            t = np.where(down > 1e-3, H / down, np.inf)
        gx, gy = t * fwd + self.g('cam_x'), t * left
        dist = np.hypot(gx, gy)
        valid = np.isfinite(t) & (fwd > 0.02) & (dist < self.g('max_range')) & (dist > self.g('min_range'))
        self.lut = (h, w, gx.astype(np.float32), gy.astype(np.float32), valid)
        self.get_logger().info('카메라 %dx%d: 바닥으로 쓰는 픽셀 %d 개 (%.0f%%)'
                               % (w, h, int(valid.sum()), 100.0 * valid.mean()))

    def map_pose(self):
        try:
            tf = self.tf_buf.lookup_transform(self.g('map_frame'), self.g('base_frame'), Time())
        except Exception:
            return None
        st = tf.header.stamp.sec + tf.header.stamp.nanosec * 1e-9
        if self.get_clock().now().nanoseconds * 1e-9 - st > 1.0:
            return None
        t, q = tf.transform.translation, tf.transform.rotation
        return t.x, t.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    # ---------- 색 ----------
    def masks(self, img):
        R, G, B = (img[..., i].astype(np.int16) for i in range(3))
        red = (R > 80) & (R > 2 * G + 20) & (R > 2 * B + 20)
        green = (G > 70) & (G > 1.5 * R + 15) & (G > 1.4 * B + 15)
        # 연한 초록: 연습 월드 바닥은 보라빛 회색 (카메라 R 126 · G 121 · B 132, 초록이 가장 낮음).
        # 출구 자리 바닥은 '회색보다 조금 초록' (사용자, Gazebo 화면, 미로 안쪽) → 이 화면의 바닥 색(맨 아래 1/4 중간값)과 비교해
        # 바닥보다 초록 쪽으로 5 % 넘게 치우친 픽셀 (조명 색이 섞여도 됨). 어두운 픽셀(바닥 밝기의 60 % 미만: 벽 그림자 · 틈)은 뺌
        h = img.shape[0]
        low = img[h * 3 // 4:].reshape(-1, 3).astype(float)
        base = np.median(low, axis=0) + 1.0
        # 기준 바닥 색은 '화면 아래가 고른 바닥일 때' 만 믿음: 벽에 바짝 붙어 아래 1/4 이 벽(어두운 보라)이면
        # 회색 바닥 · 하늘이 모두 '바닥보다 초록' 으로 잡혀 가짜 초록 (182923 5층 도착 순간 크기 2.17 m 가짜 확정 → 기록 무효)
        # → 고른 화면에서 본 바닥 색을 기억해 두고, 지금 아래 색이 그와 15 % 넘게 다르거나 고르지 않으면 연한 초록은 안 봄
        # (아래층 바닥은 (56,56,56), 5층 바닥은 (126,121,132) 로 층마다 바닥 색이 달라서 '기억해 둔 바닥 색' 과 비교하면 5층에서 초록을 못 봄
        #  — 185129 · 185926 · 193411 · 194744 5층 초록 0 번) → 기억하지 않고 '아래 1/4 이 고른가' 만 봄 (가짜 초록 화면은 표준편차 30~45, 진짜는 0~6)
        if low.std(axis=0).max() > 8.0:
            return {'red': red, 'green': green}
        bR, bG, bB = base
        Gf, Rf, Bf = G.astype(float), R.astype(float), B.astype(float)
        soft = (Gf > 0.6 * bG) & (Gf * bR > 1.05 * Rf * bG) & (Gf * bB > 1.05 * Bf * bG)
        return {'red': red, 'green': green | soft}

    def clusters(self, xs, ys, cell=0.1):
        """바닥 점들을 cell 칸으로 묶고 이웃 칸끼리 이어 덩어리로"""
        if len(xs) == 0:
            return []
        ix, iy = np.floor(xs / cell).astype(int), np.floor(ys / cell).astype(int)
        cells = {}
        for k, (a, b) in enumerate(zip(ix, iy)):
            cells.setdefault((a, b), []).append(k)
        seen, out = set(), []
        for c0 in cells:
            if c0 in seen:
                continue
            stack, members = [c0], []
            seen.add(c0)
            while stack:
                c = stack.pop()
                members += cells[c]
                for dx in (-1, 0, 1):
                    for dy in (-1, 0, 1):
                        n = (c[0] + dx, c[1] + dy)
                        if n in cells and n not in seen:
                            seen.add(n)
                            stack.append(n)
            out.append(np.array(members))
        return out

    def edge_record(self, m):
        """5 Hz 로 최근 2 초 화면을 모아 두었다가, 기울기가 3° 아래 → 5° 위로 바뀌는 순간 저장 + 평지에서 30 초마다 1 장"""
        d = self.g('save_dir')
        if not d or not self.g('edge_dump') or m.encoding not in ('rgb8', 'bgr8'):
            return
        now = time.monotonic()
        if now - getattr(self, 'ring_t', 0.0) < 0.2:
            return
        self.ring_t = now
        img = np.frombuffer(m.data, dtype=np.uint8).reshape(m.height, m.step)[:, :m.width * 3].reshape(m.height, m.width, 3)
        if m.encoding == 'bgr8':
            img = img[..., ::-1]
        ring = getattr(self, 'ring', [])
        ring = (ring + [(now, self.tilt, img.copy())])[-10:]
        self.ring = ring
        armed = getattr(self, 'edge_armed', True)
        if self.tilt < 3.0:
            self.edge_armed = True
            if now - getattr(self, 'flat_dump_t', 0.0) > 30.0 and self.floor >= 2:
                self.flat_dump_t = now
                self.dump_imgs([ring[-1]], 'flat')
        elif self.tilt > 5.0 and armed:
            self.edge_armed = False
            self.dump_imgs(ring, 'edge')

    def dump_imgs(self, items, tag):
        dd = os.path.join(self.g('save_dir'), 'edge')
        os.makedirs(dd, exist_ok=True)
        stamp = int(time.time() * 10)
        for i, (t, tl, img) in enumerate(items):
            path = os.path.join(dd, '%s_%dF_%d_%02d_tilt%.0f.ppm' % (tag, self.floor, stamp, i, tl))
            with open(path, 'wb') as f:
                f.write(b'P6\n%d %d\n255\n' % (img.shape[1], img.shape[0]))
                f.write(np.ascontiguousarray(img).tobytes())

    def on_image(self, m):
        try:
            self.edge_record(m)
        except Exception as e:
            self.get_logger().warn('화면 저장 실패: %s' % e)
        now = time.monotonic()
        if now - self.last_t < 1.0 / self.g('rate'):
            return
        self.last_t = now
        if m.encoding not in ('rgb8', 'bgr8'):
            return
        if self.tilt > self.g('tilt_max'):
            return
        mp = self.map_pose()
        if mp is None:
            return
        img = np.frombuffer(m.data, dtype=np.uint8).reshape(m.height, m.step)[:, :m.width * 3].reshape(m.height, m.width, 3)
        if m.encoding == 'bgr8':
            img = img[..., ::-1]
        if self.lut is None or self.lut[:2] != (m.height, m.width):
            self.build_lut(m.height, m.width)
        _, _, gx, gy, valid = self.lut
        self.frames += 1
        x0, y0, th = mp
        c, s = math.cos(th), math.sin(th)
        changed = False
        for color, mask in self.masks(img).items():
            sel = mask & valid
            n = int(sel.sum())
            if n < self.g('min_pixels'):
                continue
            rx, ry = gx[sel], gy[sel]
            X, Y = x0 + c * rx - s * ry, y0 + s * rx + c * ry      # 지도 좌표
            for idx in self.clusters(X, Y):
                if len(idx) < self.g('min_pixels'):
                    continue
                mx, my = float(np.median(X[idx])), float(np.median(Y[idx]))
                size = float(max(np.ptp(X[idx]), np.ptp(Y[idx])))
                changed |= self.update(color, mx, my, size, len(idx), img)
        if changed:
            self.publish()

    def update(self, color, x, y, size, npx, img):
        md = self.g('merge_dist')
        for mk in self.marks:
            if mk['color'] == color and math.hypot(mk['x'] - x, mk['y'] - y) < md:
                if mk.get('frame') == self.frames:
                    return False
                k = mk['n']
                mk['x'] = (mk['x'] * k + x) / (k + 1)
                mk['y'] = (mk['y'] * k + y) / (k + 1)
                mk['size'] = max(mk['size'], size)
                mk['n'] = k + 1
                mk['frame'] = self.frames
                if mk['n'] == self.g('confirm'):
                    self.get_logger().warn('%s 바닥 확정: %d층 map (%.2f, %.2f) 크기 약 %.2f m'
                                           % ('빨강(함정)' if color == 'red' else '초록(출구)', self.floor,
                                              mk['x'], mk['y'], mk['size']))
                    self.save(img, color)
                    return True
                return mk['n'] > self.g('confirm')
        self.marks.append({'color': color, 'x': x, 'y': y, 'size': size, 'n': 1, 'frame': self.frames})
        return False

    def save(self, img, color):
        d = self.g('save_dir')
        if not d:
            return
        os.makedirs(d, exist_ok=True)
        path = os.path.join(d, '%s_%dF_%d.ppm' % (color, self.floor, int(time.time())))
        with open(path, 'wb') as f:
            f.write(b'P6\n%d %d\n255\n' % (img.shape[1], img.shape[0]))
            f.write(np.ascontiguousarray(img).tobytes())

    def publish(self):
        ok = [{'color': mk['color'], 'x': round(mk['x'], 3), 'y': round(mk['y'], 3),
               'size': round(mk['size'], 2), 'n': mk['n']}
              for mk in self.marks if mk['n'] >= self.g('confirm')]
        self.pub.publish(String(data=json.dumps({'floor': self.floor, 'visit': self.visit, 'marks': ok})))


def main():
    rclpy.init()
    n = FloorColor()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
