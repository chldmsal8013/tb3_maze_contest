#!/bin/bash
# 1층 통과율 A/B: A = 7번째 코드(v7), B = 지금 코드. 각 3판, 동시에. 2층 도착하면 바로 끝.
cd /home/kumoh/ros2_26/lv4_tests
INH="systemd-inhibit --what=sleep:idle:handle-lid-switch --who=lv4_ab --why=AB시험 --mode=block"
(for i in 1 2 3; do ROS_DOMAIN_ID_RUN=87 GZ_PORT=23461 EXARGS='-p use_vwalls:=false -p t_unknown_w:=3.0' STOP_FLOOR=2 STOP_EXTRA=5 \
   EXPLORER_CMD="python3 /home/kumoh/ros2_26/lv4_tests/lv4_explorer_v7.py" $INH bash lv4_run.sh 14400 > ab_A_$i.out 2>&1; sleep 5; done) &
sleep 20
(for i in 1 2 3; do ROS_DOMAIN_ID_RUN=88 GZ_PORT=23462 EXARGS='-p use_vwalls:=false -p t_unknown_w:=3.0' STOP_FLOOR=2 STOP_EXTRA=5 \
   $INH bash lv4_run.sh 14400 > ab_B_$i.out 2>&1; sleep 5; done) &
wait
for f in /home/kumoh/ros2_26/lv4_runs/*/info.txt; do d=$(dirname $f); [ $(stat -c %Y $f) -gt $(stat -c %Y ab_test.sh) ] || continue
  echo "$(basename $d) $(grep -o "탐색 노드 '[^']*'" $f | grep -q v7 && echo A_v7 || echo B_now) | $(grep -m1 '★ 2층' $d/timeline.txt | cut -c1-30) | $(cat $d/stop_reason.txt 2>/dev/null)"; done
