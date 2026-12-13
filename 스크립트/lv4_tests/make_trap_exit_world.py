#!/usr/bin/env python3
"""함정 · 출구 연습용 2층 미니 탑 월드 만들기 (공식 월드 파일은 읽지 않고 처음부터 만듦)

  1층: 출발 복도 (-1 ~ 2 m) + 옆 막다른 칸 (보이지 않는 함정) → 경사로 (x 2 ~ 4, 높이 0.30 m)
  2층(맨 위층): 동쪽 복도 끝 막다른 칸에 빨간 함정 · 북쪽 칸은 테두리가 열린 출구 · 남쪽 칸은 회색 문으로 막힌 출구
  출구 밖에는 2 x 2 m 받침 (떨어지지 않게)

  python3 make_trap_exit_world.py out.world [--green] [--moving]
     --green: 출구 앞 초록 바닥 표시
     --closed: 출구 모두 회색 문으로 막고 두 출구 앞에 초록 (초록 도착 시간 = 제출 기록 시험)
     --moving: 레벨 3 처럼 튀어나왔다 들어가는 주황 벽 3개 (out.world 옆에 out.moving.json — moving_wall 노드용)
"""
import json
import math
import sys

H1 = 0.30          # 2층 바닥 높이
WALL_H = 0.30


def box(name, x, y, z, sx, sy, sz, rgb=(0.7, 0.7, 0.7), collide=True, pitch=0.0):
    col = ('<collision name="c"><geometry><box><size>%g %g %g</size></box></geometry>'
           '<surface><friction><ode><mu>100</mu><mu2>50</mu2></ode></friction></surface></collision>'
           % (sx, sy, sz)) if collide else ''
    mat = '<material><ambient>%g %g %g 1</ambient><diffuse>%g %g %g 1</diffuse></material>' % (rgb + rgb)
    return ('<model name="%s"><static>true</static><pose>%g %g %g 0 %g 0</pose><link name="l">%s'
            '<visual name="v"><geometry><box><size>%g %g %g</size></box></geometry>%s</visual></link></model>\n'
            % (name, x, y, z, pitch, col, sx, sy, sz, mat))


def wall(name, x1, y1, x2, y2, z0, h=WALL_H, t=0.05):
    cx, cy = (x1 + x2) / 2, (y1 + y2) / 2
    if abs(x2 - x1) > abs(y2 - y1):
        return box(name, cx, cy, z0 + h / 2, abs(x2 - x1) + t, t, h)
    return box(name, cx, cy, z0 + h / 2, t, abs(y2 - y1) + t, h)


def main():
    out = sys.argv[1]
    green = '--green' in sys.argv
    m = []
    # ---- 1층 (z 0) ----
    g1 = 0.6   # 1층 벽은 경사로 옆까지 이어지므로 높게
    m.append(wall('f1_back', -1.0, -0.5, -1.0, 0.5, 0, g1))
    m.append(wall('f1_s', -1.0, -0.5, 4.0, -0.5, 0, g1))
    m.append(wall('f1_n1', -1.0, 0.5, 0.5, 0.5, 0, g1))
    m.append(wall('f1_n2', 1.3, 0.5, 4.0, 0.5, 0, g1))
    # 옆 막다른 칸 (x 0.5 ~ 1.3, y 0.5 ~ 1.5) — 끝에 보이지 않는 함정
    m.append(wall('f1_stub_w', 0.5, 0.5, 0.5, 1.5, 0, g1))
    m.append(wall('f1_stub_e', 1.3, 0.5, 1.3, 1.5, 0, g1))
    m.append(wall('f1_stub_n', 0.5, 1.5, 1.3, 1.5, 0, g1))
    # 경사로 x 2 ~ 4
    L = math.hypot(2.0, H1)
    pitch = -math.atan2(H1, 2.0)
    m.append(box('ramp', 3.0, 0, H1 / 2 - 0.02 / math.cos(pitch), L, 1.0, 0.04, (0.6, 0.6, 0.6), True, pitch))
    # ---- 2층 받침 (x 4 ~ 10, y -3 ~ 3) + 출구 밖 받침 ----
    m.append(box('deck', 7.0, 0, H1 / 2, 6.0, 6.0, H1, (0.75, 0.75, 0.75)))
    m.append(box('landing', 7.0, 4.0, H1 / 2, 2.0, 2.0, H1, (0.75, 0.75, 0.75)))
    z = H1
    # 테두리
    m.append(wall('u_w1', 4.0, -3.0, 4.0, -0.5, z))
    m.append(wall('u_w2', 4.0, 0.5, 4.0, 3.0, z))
    m.append(wall('u_e', 10.0, -3.0, 10.0, 3.0, z))
    m.append(wall('u_n1', 4.0, 3.0, 6.5, 3.0, z))
    m.append(wall('u_n2', 7.5, 3.0, 10.0, 3.0, z))          # x 6.5 ~ 7.5 열림 = 출구
    m.append(wall('u_s1', 4.0, -3.0, 6.5, -3.0, z))
    m.append(wall('u_s2', 7.5, -3.0, 10.0, -3.0, z))
    m.append(box('gate_s', 7.0, -3.0, z + 0.15, 1.0, 0.10, 0.30, (0.5, 0.5, 0.5)))   # 막힌 출구 (회색 문)
    # 복도: 동서 (y -0.5 ~ 0.5) + 남북 (x 6.5 ~ 7.5)
    m.append(wall('c_n1', 4.0, 0.5, 6.5, 0.5, z))
    m.append(wall('c_n2', 7.5, 0.5, 10.0, 0.5, z))
    m.append(wall('c_s1', 4.0, -0.5, 6.5, -0.5, z))
    m.append(wall('c_s2', 7.5, -0.5, 10.0, -0.5, z))
    m.append(wall('c_w1', 6.5, 0.5, 6.5, 3.0, z))
    m.append(wall('c_e1', 7.5, 0.5, 7.5, 3.0, z))
    m.append(wall('c_w2', 6.5, -0.5, 6.5, -3.0, z))
    m.append(wall('c_e2', 7.5, -0.5, 7.5, -3.0, z))
    # 동쪽 막다른 칸 끝 빨간 함정 (x 9 ~ 10)
    m.append(box('trap_red', 9.5, 0, z + 0.002, 0.9, 0.9, 0.004, (0.85, 0.05, 0.05), False))
    if '--moving' in sys.argv:
        # 레벨 3 과 같은 방식: p1 = 벽 밖에 숨음, p2 = 통로 쪽으로 0.25 m, 10 초 주기, 박자 1/3 씩 어긋남
        mv = [dict(name='moving_wall_1', x1=0.0, y1=0.56, x2=0.0, y2=0.31, z=0.15, lx=0.6, ly=0.1, period=10.0, phase=0.0),
              dict(name='moving_wall_2', x1=5.5, y1=-0.56, x2=5.5, y2=-0.31, z=z + 0.15, lx=0.6, ly=0.1, period=10.0, phase=2.0944),
              dict(name='moving_wall_3', x1=6.44, y1=2.0, x2=6.69, y2=2.0, z=z + 0.15, lx=0.1, ly=0.6, period=10.0, phase=4.1888)]
        for w in mv:
            m.append(box(w['name'], w['x1'], w['y1'], w['z'], w['lx'], w['ly'], 0.3, (0.95, 0.55, 0.05)))
        json.dump(mv, open(out.replace('.world', '.moving.json'), 'w'))
    if green or '--closed' in sys.argv:
        m.append(box('exit_green', 7.0, 2.7, z + 0.002, 0.48, 0.48, 0.004, (0.1, 0.8, 0.2), False))
    if '--closed' in sys.argv:
        # 출구 모두 막힘 (연습 월드처럼): 북쪽 틈도 회색 문, 남쪽 막힌 출구 앞에도 초록
        m.append(box('gate_n', 7.0, 3.0, z + 0.15, 1.0, 0.10, 0.30, (0.5, 0.5, 0.5)))
        m.append(box('exit_green_s', 7.0, -2.7, z + 0.002, 0.48, 0.48, 0.004, (0.1, 0.8, 0.2), False))
    world = ('<?xml version="1.0"?>\n<sdf version="1.6"><world name="default">\n'
             '<include><uri>model://ground_plane</uri></include><include><uri>model://sun</uri></include>\n'
             '<plugin name="gazebo_ros_state" filename="libgazebo_ros_state.so"><ros><namespace>/gazebo</namespace></ros>'
             '<update_rate>20.0</update_rate></plugin>\n' + ''.join(m) + '</world></sdf>\n')
    open(out, 'w').write(world)
    print(out, len(m), '개 모델')


if __name__ == '__main__':
    main()
