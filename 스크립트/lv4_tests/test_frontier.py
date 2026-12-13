import sys, time, types
import numpy as np
sys.path.insert(0, sys.argv[1])
from frontier import GridPlanner
def make(grid_rows, res=0.05):
    # 문자 지도: '#' 벽, '.' 빈칸, '?' 모름. 한 글자 = 0.1 m → 0.05 해상도로 2배
    H = len(grid_rows); W = len(grid_rows[0])
    a = np.full((H * 2, W * 2), -1, dtype=np.int16)
    for r, row in enumerate(grid_rows):
        for c, ch in enumerate(row):
            v = {'#': 100, '.': 0, '?': -1}[ch]
            a[r*2:r*2+2, c*2:c*2+2] = v
    a = a[::-1]                                   # 위쪽 줄이 y 큰 쪽
    m = types.SimpleNamespace()
    m.info = types.SimpleNamespace(resolution=res, width=W*2, height=H*2,
                                   origin=types.SimpleNamespace(position=types.SimpleNamespace(x=0.0, y=0.0)))
    m.data = a.flatten().tolist()
    return m
ok = True
# 1) 복도 끝이 '모름' → frontier
rows = ['##############',
        '#............?',
        '#............?',
        '#............?',
        '#............?',
        '#............?',
        '##############']
p = GridPlanner(); p.set_map(make(rows))
r = p.plan(0.35, 0.35, set(), set())
print('1)', r and r['kind'], r and [round(v, 2) for v in r['goal']], r and round(r['cost'], 2))
ok &= r is not None and r['kind'] == 'frontier' and r['goal'][0] > 1.0
# 2) 다 막힌 방: frontier 없음 → 벽 근처 안 간 곳
rows2 = ['##############',
         '#............#',
         '#............#',
         '#............#',
         '#............#',
         '#............#',
         '##############']
p.set_map(make(rows2))
r = p.plan(0.35, 0.35, set(), set())
print('2)', r and r['kind'], r and [round(v, 2) for v in r['goal']])
ok &= r is not None and r['kind'] == 'wall'
# 3) 다 방문했으면 None
vis = {(kx, ky) for kx in range(-2, 20) for ky in range(-2, 10)}
r = p.plan(0.35, 0.35, vis, set())
print('3)', r)
ok &= r is None
# 4) 가상 벽으로 복도를 막으면 그 너머 frontier 는 못 감
rows4 = ['##############',
         '#............?',
         '#............?',
         '#............?',
         '##############']
pts = np.array([[0.75, y] for y in np.arange(0.0, 0.5, 0.02)])
p.set_map(make(rows4), pts)
r = p.plan(0.3, 0.25, set(), set())
print('4)', r and r['kind'], r and [round(v, 2) for v in r['goal']])
ok &= r is None or r['goal'][0] < 0.75
# 5) 속도: 20 m × 20 m 지도
big = ['#' * 200] + ['#' + '.' * 198 + '#' for _ in range(198)] + ['#' * 200]
big[100] = '#' + '.' * 150 + '?' * 48 + '#'
t = time.time(); p.set_map(make(big)); r = p.plan(1.0, 1.0, set(), set()); dt = time.time() - t
print('5) 20x20 m 계획 %.2f 초, 목표 %s' % (dt, r and r['kind']))
ok &= dt < 2.0
print('전체', '통과' if ok else '실패')
