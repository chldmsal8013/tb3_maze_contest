#!/bin/bash
# 2D 회귀 2 종 (5x5 · 8x8) 동시에
D=/home/kumoh/ros2_26/lv4_tests/regress; i=0
for cfg in "1 5 5 0.8" "3 8 8 0.8"; do set -- $cfg; bash $D/run2d.sh $1 $2 $3 $4 900 $((95+i)) > $D/batch_$i.out 2>&1 & i=$((i+1)); done
wait; cat $D/batch_[01].out | grep RESULT; grep -h Traceback -A6 $D/ex_*_0.8.log | head -8
