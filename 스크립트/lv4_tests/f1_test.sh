#!/bin/bash
# 1층 지도 기반 탐색 시험: 같은 코드 2판 동시 (도메인 87 · 88), 5층까지
cd /home/kumoh/ros2_26/lv4_tests
INH="systemd-inhibit --what=sleep:idle:handle-lid-switch --who=lv4_f1 --why=1층탐색시험 --mode=block"
ROS_DOMAIN_ID_RUN=87 GZ_PORT=23461 EXARGS='-p use_vwalls:=false -p t_unknown_w:=3.0' STOP_FLOOR=5 STOP_EXTRA=120 $INH bash lv4_run.sh 14400 > f1_A.out 2>&1 &
sleep 20
ROS_DOMAIN_ID_RUN=88 GZ_PORT=23462 EXARGS='-p use_vwalls:=false -p t_unknown_w:=3.0' STOP_FLOOR=5 STOP_EXTRA=120 $INH bash lv4_run.sh 14400 > f1_B.out 2>&1 &
wait
