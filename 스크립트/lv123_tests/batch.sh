#!/bin/bash
# 레벨별 여러 번 돌려 결과 요약. 사용: bash batch.sh "maze_practice:2 maze_final:3 maze_advanced:3"
for spec in $1; do
  m=${spec%%:*}; n=${spec##*:}
  for i in $(seq 1 $n); do
    echo "### $m $i/$n"
    bash /home/kumoh/ros2_26/lv123_tests/run_level.sh $m 400 2>&1 | grep -E "lv123_runs|탈출 성공|시간 초과|충돌 의심 [0-9]|함정" | head -6
  done
done
