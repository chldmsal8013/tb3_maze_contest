#!/usr/bin/env python3
"""시험 월드(make_trap_exit_world.py) 전용 심판 흉내 — 로봇 코드가 아니라 환경 쪽 (평가 때 심판이 하는 일)
  - 함정 칸에 로봇 중심이 들어가면 출발점으로 순간이동 (알림 없음, timeline 에만 기록)
  - 출구 지점 반지름 0.35 m 안에 들어가면 탈출 시간 기록
  시간은 시뮬레이션 시간, 로봇이 처음 움직인 순간부터 (maze_judge 와 같음)
  python3 test_judge.py <로그 파일> <로봇 이름>
"""
import math
import sys

import rclpy
from gazebo_msgs.srv import GetEntityState, SetEntityState
from rclpy.node import Node

START = (-0.5, 0.0, 0.0)
TRAPS = [('1층 보이지 않는 함정', 0.5, 1.3, 1.05, 1.5, -1.0, 0.15),
         ('2층 빨간 함정', 9.05, 9.95, -0.45, 0.45, 0.2, 9.0)]
EXIT = (7.0, 3.0, 0.35)


class Judge(Node):
    def __init__(self, logf, name):
        super().__init__('test_judge', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.f = open(logf, 'a')
        self.name = name
        self.get = self.create_client(GetEntityState, '/gazebo/get_entity_state')
        self.set = self.create_client(SetEntityState, '/gazebo/set_entity_state')
        self.t0 = None
        self.done = False
        self.n_trap = 0
        self.busy = False
        self.create_timer(0.1, self.tick)
        self.say('시험 심판 시작')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def say(self, s):
        t = 0.0 if self.t0 is None else self.now() - self.t0
        line = 'sim %7.1fs | %s' % (t, s)
        print(line, flush=True)
        self.f.write(line + '\n')
        self.f.flush()

    def tick(self):
        if self.busy or self.done or not self.get.service_is_ready():
            return
        self.busy = True
        req = GetEntityState.Request()
        req.name = self.name
        req.reference_frame = 'world'
        self.get.call_async(req).add_done_callback(self.on_state)

    def on_state(self, fut):
        self.busy = False
        r = fut.result()
        if r is None or not r.success:
            return
        p = r.state.pose.position
        if self.t0 is None:
            if math.hypot(p.x - START[0], p.y - START[1]) > 0.05:
                self.t0 = self.now()
                self.say('출발 (시간 측정 시작)')
            return
        for nm, x0, x1, y0, y1, z0, z1 in TRAPS:
            if x0 <= p.x <= x1 and y0 <= p.y <= y1 and z0 <= p.z <= z1:
                self.n_trap += 1
                self.say('함정! %s (%.2f, %.2f) → 출발점으로 순간이동 (%d 번째)' % (nm, p.x, p.y, self.n_trap))
                self.teleport()
                return
        if p.z > 0.2 and math.hypot(p.x - EXIT[0], p.y - EXIT[1]) < EXIT[2]:
            self.done = True
            self.say('★ 탈출 성공 — 함정 %d 번' % self.n_trap)

    def teleport(self):
        req = SetEntityState.Request()
        req.state.name = self.name
        req.state.reference_frame = 'world'
        req.state.pose.position.x, req.state.pose.position.y, req.state.pose.position.z = START[0], START[1], 0.02
        req.state.pose.orientation.z = math.sin(START[2] / 2)
        req.state.pose.orientation.w = math.cos(START[2] / 2)
        self.set.call_async(req)


def main():
    rclpy.init()
    n = Judge(sys.argv[1], sys.argv[2])
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
