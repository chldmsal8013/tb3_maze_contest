#!/bin/bash
# 고리 닫기 끈 SLAM 으로 2판 동시: A = 1층 지도 기반 탐색 켬 (도메인 87), B = 끔 (하이브리드만, 도메인 88), 5층까지
cd /home/kumoh/ros2_26/lv4_tests
INH="systemd-inhibit --what=sleep:idle:handle-lid-switch --who=lv4_slam --why=SLAM설정시험 --mode=block gnome-session-inhibit --inhibit suspend:idle"
BAG=1 ROS_DOMAIN_ID_RUN=87 GZ_PORT=23461 EXARGS='-p use_vwalls:=false -p t_unknown_w:=3.0 -p f1_frontier:=true' STOP_FLOOR=5 STOP_EXTRA=0 $INH bash lv4_run.sh 14400 > slam_A.out 2>&1 &
sleep 20
BAG=1 ROS_DOMAIN_ID_RUN=88 GZ_PORT=23462 EXARGS='-p use_vwalls:=false -p t_unknown_w:=3.0 -p f1_frontier:=true' STOP_FLOOR=5 STOP_EXTRA=0 $INH bash lv4_run.sh 14400 > slam_B.out 2>&1 &
wait
for d in $(ls -td ~/ros2_26/lv4_runs/*/ | head -2); do echo "$d | $(grep -o 'f1_frontier:=[a-z]*' $d/info.txt) | $(grep '★' $d/timeline.txt | cut -c1-40 | tr '\n' ' ') | $(cat $d/stop_reason.txt 2>/dev/null)"; done
