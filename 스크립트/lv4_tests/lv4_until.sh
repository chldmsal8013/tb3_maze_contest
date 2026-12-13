#!/bin/bash
# 마감까지 도메인 87 · 88 에서 판을 계속 돌림
#  - 새 판은 START_UNTIL 전까지만 시작, 판마다 실제 PER_RUN 초 제한
#  - STOP_AT 이 되면 도메인 87 · 88 의 내 프로세스만 정리
START_UNTIL=${START_UNTIL:-19:32}; STOP_AT=${STOP_AT:-19:56}; PER_RUN=${PER_RUN:-1440}
EX='-p use_vwalls:=false -p t_unknown_w:=3.0 -p f1_frontier:=true -p near_deadend:=3.0'
T=/home/kumoh/ros2_26/lv4_tests; LOG=$T/lv4_until.log
running() { for p in $(pgrep -f lv4_run3.sh); do tr '\0' '\n' < /proc/$p/environ 2>/dev/null | grep -qx ROS_DOMAIN_ID_RUN=$1 && echo $p; done; }
dom_pids() { for p in $(pgrep -f "gzserver|install/tb3_maze/lib|cartographer|ros2 bag record|robot_state_publisher|ros2 launch|ros2 run|lv4_run3.sh|systemd-inhibit|moving_wall|test_judge"); do
  d=$(tr '\0' '\n' < /proc/$p/environ 2>/dev/null | grep -E '^ROS_DOMAIN_ID(_RUN)?=' | head -1 | cut -d= -f2); [ "$d" = "$1" ] && echo $p; done; }
now_s() { date +%s; }
until_s() { date -d "$1" +%s; }
echo "$(date +%T) 시작: 새 판 ~$START_UNTIL, 정리 $STOP_AT, 판당 ${PER_RUN}s" >> $LOG
while [ $(now_s) -lt $(until_s $STOP_AT) ]; do
  for D in 87 88; do
    [ -n "$(running $D)" ] && continue
    [ $(now_s) -ge $(until_s $START_UNTIL) ] && continue
    sleep 8; [ -n "$(running $D)" ] && continue
    PORT=$((23374 + D))
    ( cd $T && BAG=1 ROS_DOMAIN_ID_RUN=$D GZ_PORT=$PORT EXARGS="$EX" STOP_FLOOR=5 STOP_EXTRA=0 setsid nohup systemd-inhibit --what=sleep:idle:handle-lid-switch --who=lv4_until --why=기록모으기 --mode=block bash lv4_run3.sh $PER_RUN > $T/until_$D.out 2>&1 < /dev/null & )
    sleep 20; R=$(ls -td /home/kumoh/ros2_26/lv4_runs/*/ | head -1)
    echo "$(date +%T) 도메인 $D 새 판 $(basename $R)" >> $LOG
    echo "- \`$(basename $R)\` (도메인 $D, 마감 전 기록 모으기, 판당 ${PER_RUN}s 제한) 시작" >> /home/kumoh/ros2_26/lv4_주행기록.md
  done
  sleep 15
done
echo "$(date +%T) 마감 → 도메인 87 · 88 정리" >> $LOG
for D in 87 88; do
  P=$(dom_pids $D)
  for p in $P; do ps -o args= -p $p 2>/dev/null | grep -q "bag record" && kill -INT $p; done
  sleep 3; for p in $(dom_pids $D); do kill -TERM $p 2>/dev/null; done
  sleep 5; for p in $(dom_pids $D); do kill -KILL $p 2>/dev/null; done
done
for R in $(ls -td /home/kumoh/ros2_26/lv4_runs/*/ | head -4); do [ -f $R/stop_reason.txt ] || echo "마감(20:00 기록 공유)으로 정리" > $R/stop_reason.txt; done
echo "$(date +%T) 정리 끝" >> $LOG
