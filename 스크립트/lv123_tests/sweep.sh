#!/bin/bash
# 파라미터 시험: bash sweep.sh <maze> <회수> "이름|-p a:=1 -p b:=2" "이름|..." ...
MAZE=$1; N=$2; shift 2
for spec in "$@"; do
  name=${spec%%|*}; args=${spec#*|}
  for i in $(seq 1 $N); do
    echo "### $name $i/$N ($args)"
    bash /home/kumoh/ros2_26/lv123_tests/run_level.sh $MAZE 300 $args 2>&1 | grep -E "lv123_runs|탈출 성공|시간 초과|충돌 의심 [0-9]+ 회 \(" | head -5
  done
done
