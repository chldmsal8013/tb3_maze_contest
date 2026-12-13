"""레벨 4 탐색용 경로 계획 (주행 중 SLAM 이 그린 지도만 씀)

목표 두 종류:
- frontier : 갈 수 있는 빈칸 중 '모르는 칸' 바로 옆 → 아직 안 본 곳
- 벽 근처 안 간 곳 : 벽에서 0.2~0.4 m 떨어진 갈 수 있는 빈칸 중 로봇이 아직 안 지나간 곳
  (경사로 아래쪽은 2D LiDAR 에 '벽' 처럼 보여서 frontier 가 안 생김 → 벽 따라가기처럼 벽 앞까지 가 봐야 경사로에 올라탐)

지도(0.05 m)를 0.1 m 칸으로 줄여서 계산. numpy + heapq 만 씀 (이 PC 는 scipy · OpenCV 를 못 씀).
"""
import heapq
import math

import numpy as np

FREE, UNKNOWN, OCC = 0, 1, 2


def _convex_hull(pts):
    """(N, 2) 점들의 볼록 껍질 꼭짓점 (monotone chain)"""
    pts = np.unique(pts, axis=0)
    if len(pts) < 3:
        return pts
    def half(seq):
        h = []
        for p in seq:
            while len(h) >= 2 and (h[-1][0] - h[-2][0]) * (p[1] - h[-2][1]) - (h[-1][1] - h[-2][1]) * (p[0] - h[-2][0]) <= 0:
                h.pop()
            h.append(p)
        return h[:-1]
    return np.array(half(pts) + half(pts[::-1]))


class GridPlanner:
    def __init__(self, cell=0.1, occ_thresh=65, free_thresh=25, clear_cells=2, near_wall_cells=4,
                 min_goal_dist=0.4, frontier_weight=0.7, wall_penalty=1.5, frontier_wall_cells=6, enclose_min=5, enclose_range=2.5):
        self.cell = cell
        self.occ_thresh = occ_thresh
        self.free_thresh = free_thresh
        self.clear = clear_cells           # 벽에서 이 칸 수 이상 떨어져야 지나감 (로봇 반폭 + 여유)
        self.near_wall = near_wall_cells   # 벽에서 이 칸 수 이하면 '벽 근처'
        self.min_goal = min_goal_dist
        self.fw = frontier_weight          # frontier 는 거리 × 이 값 (먼저 감)
        self.fwall = frontier_wall_cells   # 벽에서 이 칸 수 안의 frontier 만 (미로 밖 빈 땅은 끝없이 열려 있음)
        self.enc_min = enclose_min         # frontier 에서 8방향 중 이만큼은 enclose_range 안에 벽이 보여야 (미로 안)
        self.enc_rng = enclose_range
        self.de_depth = 0.5                # 막다른 곳: 열린 쪽 이만큼 앞이 좁은 통로여야 (얕은 홈 제외)
        self.wp = wall_penalty             # 벽 근처 목표는 거리 + 이 값(m) (가까운 frontier 가 없을 때 감)
        self.near_de = 0.0                 # 이 거리(m) 안 막다른 곳은 점수 × near_de_f → 지나가는 길에 바로 확인 (경사로는 막다른 곳처럼 보임)
        self.near_de_f = 0.3
        self.grid = None

    # ---------- 지도 ----------
    def set_map(self, msg, extra_pts=None):
        """OccupancyGrid → 0.1 m 칸 (FREE / UNKNOWN / OCC). extra_pts: 지도 좌표 가상 벽 점 (N, 2)"""
        info = msg.info
        res = info.resolution
        f = max(1, int(round(self.cell / res)))
        h, w = info.height, info.width
        data = np.asarray(msg.data, dtype=np.int16).reshape(h, w)
        H, W = h // f, w // f
        data = data[:H * f, :W * f].reshape(H, f, W, f)
        occ = (data >= self.occ_thresh).any(axis=(1, 3))
        free = ((data >= 0) & (data < self.free_thresh)).any(axis=(1, 3))
        g = np.full((H, W), UNKNOWN, dtype=np.int8)
        g[free] = FREE
        g[occ] = OCC
        self.ox, self.oy = info.origin.position.x, info.origin.position.y
        self.res = res * f
        if extra_pts is not None and len(extra_pts):
            ix = np.floor((extra_pts[:, 0] - self.ox) / self.res).astype(int)
            iy = np.floor((extra_pts[:, 1] - self.oy) / self.res).astype(int)
            ok = (ix >= 0) & (ix < W) & (iy >= 0) & (iy < H)
            g[iy[ok], ix[ok]] = OCC
        self.grid = g
        self.dist = self._wall_dist(g == OCC, max(self.clear, self.near_wall, self.fwall) + 1)

    @staticmethod
    def _dilate(m):
        o = m.copy()
        o[1:, :] |= m[:-1, :]
        o[:-1, :] |= m[1:, :]
        o[:, 1:] |= m[:, :-1]
        o[:, :-1] |= m[:, 1:]
        return o

    def _wall_dist(self, occ, kmax):
        """벽까지 칸 수 (kmax 까지, 4방향 · 8방향 번갈아 넓혀 원에 가깝게)"""
        d = np.full(occ.shape, kmax, dtype=np.int16)
        cur = occ.copy()
        d[cur] = 0
        for k in range(1, kmax):
            nxt = self._dilate(cur)
            if k % 2 == 0:                                  # 대각선도 넓힘
                diag = cur.copy()
                diag[1:, 1:] |= cur[:-1, :-1]
                diag[:-1, :-1] |= cur[1:, 1:]
                diag[1:, :-1] |= cur[:-1, 1:]
                diag[:-1, 1:] |= cur[1:, :-1]
                nxt |= diag
            new = nxt & ~cur
            d[new] = k
            cur = nxt
        return d

    def enclosed(self, r, c):
        """8방향으로 비춰 enc_rng 안에 벽이 있는 방향 수 (모름 · 빈칸은 통과)"""
        g = self.grid
        H, W = g.shape
        n = int(self.enc_rng / self.res)
        hits = 0
        for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
            rr, cc = r, c
            for _ in range(n if not (dr and dc) else int(n / 1.414)):
                rr += dr
                cc += dc
                if not (0 <= rr < H and 0 <= cc < W):
                    break
                if g[rr, cc] == OCC:
                    hits += 1
                    break
        return hits

    def deadend(self, r, c, rng=0.7, nray=16):
        """막다른 곳: 16방향으로 rng 안에 벽(OCC) 없는 '열린' 방향이 한 덩어리 (≤ 5개, 약 110°) 뿐인 칸.
        경사로는 평지 LiDAR 에 경사로 안쪽 약 1 m 가 짧은 벽으로 찍혀 지도에서 막다른 복도처럼 보임 (SLAM 시험 8 녹화 확인)"""
        g = self.grid
        H, W = g.shape
        n = int(rng / self.res)
        op = []
        for i in range(nray):
            a = 2 * math.pi * i / nray
            ca, sa = math.cos(a), math.sin(a)
            hit = False
            for k in range(1, n + 1):
                rr, cc = int(round(r + sa * k)), int(round(c + ca * k))
                if not (0 <= rr < H and 0 <= cc < W):
                    break
                if g[rr, cc] == OCC:
                    hit = True
                    break
            op.append(not hit)
        cnt = sum(op)
        if cnt == 0 or cnt > 5:
            return False
        arcs = sum(1 for i in range(nray) if op[i] and not op[i - 1])
        if arcs != 1:
            return False
        # 얕은 홈은 뺌: 열린 쪽으로 depth 만큼 나간 곳에서 좌우 0.6 m 안에 둘 다 벽이 있어야 '좁은 통로 끝' (경사로 입구처럼)
        ang = [2 * math.pi * i / nray for i in range(nray) if op[i]]
        ox_, oy_ = sum(math.cos(a) for a in ang), sum(math.sin(a) for a in ang)
        a0 = math.atan2(oy_, ox_)
        dk = self.de_depth / self.res
        pr, pc = r + math.sin(a0) * dk, c + math.cos(a0) * dk
        for side in (math.pi / 2, -math.pi / 2):
            ca, sa = math.cos(a0 + side), math.sin(a0 + side)
            hit = False
            for k in range(1, int(0.6 / self.res) + 1):
                rr, cc = int(round(pr + sa * k)), int(round(pc + ca * k))
                if not (0 <= rr < H and 0 <= cc < W):
                    break
                if g[rr, cc] == OCC:
                    hit = True
                    break
            if not hit:
                return False
        return True

    def to_cell(self, x, y):
        return int(math.floor((y - self.oy) / self.res)), int(math.floor((x - self.ox) / self.res))

    def to_xy(self, r, c):
        return self.ox + (c + 0.5) * self.res, self.oy + (r + 0.5) * self.res

    def key(self, x, y):
        """지도 원점과 상관없는 칸 이름 (방문 · 실패 기록용)"""
        return int(math.floor(x / self.cell)), int(math.floor(y / self.cell))

    # ---------- 계획 ----------
    def plan(self, rx, ry, visited, banned, deadends=False, outside=False, edge=False, wall_extra=0.0):
        """로봇 (rx, ry) 에서 가장 가까운 목표까지 경로. visited/banned: key 집합.
        돌려줌: dict(kind, goal(x, y), path[(x, y)...], cost) 또는 None"""
        if self.grid is None:
            return None
        g, dist = self.grid, self.dist
        H, W = g.shape
        passable = (g == FREE) & (dist >= self.clear)
        r0, c0 = self.to_cell(rx, ry)
        if not (0 <= r0 < H and 0 <= c0 < W):
            return None
        if not passable[r0, c0]:                            # 벽에 붙어 있으면 가까운 지나갈 칸에서 시작
            best = None
            for dr in range(-3, 4):
                for dc in range(-3, 4):
                    r, c = r0 + dr, c0 + dc
                    if 0 <= r < H and 0 <= c < W and passable[r, c]:
                        dd = dr * dr + dc * dc
                        if best is None or dd < best[0]:
                            best = (dd, r, c)
            if best is None:
                return None
            r0, c0 = best[1], best[2]
        # frontier: 지나갈 칸 중 4방향 이웃에 '모름' 이 있는 칸
        unk = g == UNKNOWN
        nb_unk = np.zeros_like(unk)
        nb_unk[1:, :] |= unk[:-1, :]
        nb_unk[:-1, :] |= unk[1:, :]
        nb_unk[:, 1:] |= unk[:, :-1]
        nb_unk[:, :-1] |= unk[:, 1:]
        frontier = passable & nb_unk & (dist <= self.fwall)
        # 위층: 테두리 틈 너머 바깥 경계는 벽에서 멀 수 있음 → 벽 거리 조건 없이 '벽에 덜 둘러싸인' 경계를 출구 후보로
        frontier_out = passable & nb_unk if outside else frontier
        near_wall = passable & (dist <= self.near_wall)
        # edge: 맨 위층은 출구가 바깥 테두리(네모 둘레) 쪽 → 지금까지 그린 벽의 바깥 둘레 0.8 m 안 목표를 싸게
        # (둘레 = 벽 칸 행·열의 1 · 99 퍼센트 — 지도에서 그때그때 구함, 좌표 미리 안 넣음)
        edge_m = None
        if edge:
            occ_r, occ_c = np.nonzero(g == OCC)
            if len(occ_r) > 50:
                # SLAM 지도는 층마다 돌아가 있을 수 있음 → 축 정렬 상자 대신 벽 칸의 볼록 껍질(convex hull) 둘레에서 0.8 m 안
                hull = _convex_hull(np.stack([occ_r, occ_c], 1).astype(float))
                rr_, cc_ = np.indices((H, W))
                P_ = np.stack([rr_.ravel(), cc_.ravel()], 1).astype(float)
                dmin = np.full(len(P_), 1e9)
                for i in range(len(hull)):
                    a_, b_ = hull[i], hull[(i + 1) % len(hull)]
                    ab = b_ - a_
                    t = np.clip(((P_ - a_) @ ab) / max(ab @ ab, 1e-9), 0, 1)
                    dmin = np.minimum(dmin, np.hypot(*(P_ - (a_ + t[:, None] * ab)).T))
                edge_m = (dmin < 0.8 / self.res).reshape(H, W)
        def eb(r, c, f):
            return f if edge_m is not None and edge_m[r, c] else 1.0
        # 다익스트라 (벽에 가까운 칸은 조금 비싸게 → 복도 가운데로)
        INF = 1e9
        cost = np.full((H, W), INF)
        parent = np.full((H, W), -1, dtype=np.int64)
        cost[r0, c0] = 0.0
        pq = [(0.0, r0, c0)]
        steps = ((1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
                 (1, 1, 1.414), (1, -1, 1.414), (-1, 1, 1.414), (-1, -1, 1.414))
        best = None
        min_cells = self.min_goal / self.res
        while pq:
            cst, r, c = heapq.heappop(pq)
            if cst > cost[r, c]:
                continue
            if best is not None and cst * self.fw * (0.3 if edge_m is not None else 1.0) > best[0]:
                break                                       # 더 싼 목표는 이제 없음
            wpen = (self.wp + wall_extra) / self.res
            if cst >= min_cells:
                x, y = self.to_xy(r, c)
                k = self.key(x, y)
                if k not in banned:
                    fo = frontier_out[r, c]
                    enc = self.enclosed(r, c) if fo else 0
                    if frontier[r, c] and enc >= self.enc_min:
                        sc = cst * self.fw * eb(r, c, 0.6)
                        if best is None or sc < best[0]:
                            best = (sc, r, c, 'frontier')
                    elif fo and outside and enc < self.enc_min:
                        # 위층: 벽에 덜 둘러싸인 frontier = 테두리 벽에 뚫린 틈 너머 바깥 → 출구 후보, 가장 먼저
                        sc = cst * self.fw * 0.5
                        if best is None or sc < best[0]:
                            best = (sc, r, c, 'exit')
                    elif near_wall[r, c] and k not in visited:
                        de_sc = cst * self.fw * eb(r, c, 0.3)
                        if cst * self.res < self.near_de:
                            de_sc *= self.near_de_f     # 가까운 막다른 곳은 지금 확인 (174029 1층: 경사로 막다른 곳 옆을 230 초에 지나쳐 550 초에 돌아옴)
                        if deadends and (best is None or de_sc < best[0]) and self.deadend(r, c):
                            best = (de_sc, r, c, 'edge_deadend' if eb(r, c, 0) == 0 else 'deadend')     # 막다른 곳 끝까지 (경사로 · 출구 자리일 수 있음)
                        elif best is None or (cst + wpen + (eb(r, c, 0) * 3.0 / self.res if edge_m is not None else 0)) < best[0]:
                            # 맨 위층: 안쪽 '벽 근처 안 간 곳' 은 +3 m (테두리 쪽 막다른 곳 · 경계를 먼저)
                            best = (cst + wpen + (eb(r, c, 0) * 3.0 / self.res if edge_m is not None else 0), r, c, 'wall')
            for dr, dc, w in steps:
                nr, nc = r + dr, c + dc
                if 0 <= nr < H and 0 <= nc < W and passable[nr, nc]:
                    if dr and dc and not (passable[r + dr, c] and passable[r, c + dc]):
                        continue                            # 모서리 대각선 통과 금지
                    extra = 3.0 if dist[nr, nc] <= self.clear else (1.0 if dist[nr, nc] == self.clear + 1 else 0.0)
                    nc_ = cst + w + extra
                    if nc_ < cost[nr, nc]:
                        cost[nr, nc] = nc_
                        parent[nr, nc] = r * W + c
                        heapq.heappush(pq, (nc_, nr, nc))
        if best is None:
            return None
        _, r, c, kind = best
        cells = []
        while True:
            cells.append((r, c))
            p = parent[r, c]
            if p < 0:
                break
            r, c = divmod(int(p), W)
        cells.reverse()
        path = [self.to_xy(r, c) for r, c in cells]
        return {'kind': kind, 'goal': path[-1], 'path': path, 'cost': float(cost[cells[-1]]) * self.res}
