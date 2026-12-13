#!/bin/bash
# 하이브리드 레벨 4 한 판 (덮개 닫아도 절전 안 됨)
ROS_DOMAIN_ID_RUN=88 GZ_PORT=23462 EXARGS='-p use_vwalls:=false -p t_unknown_w:=3.0' STOP_FLOOR=5 STOP_EXTRA=120 \
  systemd-inhibit --what=sleep:idle:handle-lid-switch --who=lv4_run --why="레벨4 주행 시험" --mode=block \
  bash /home/kumoh/ros2_26/lv4_tests/lv4_run.sh 14400 2>&1 | grep -v "^\[INFO\] \[launch"
