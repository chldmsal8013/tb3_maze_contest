# tb3_maze 대회 코드 (ROS 2 Humble · Gazebo 11)

교수님이 주신 `tb3_maze` 에서 **바뀐 파일만** 들어 있음. 원본 위에 `tb3_maze/` 를 덮어쓰고 빌드.

```
cp -r tb3_maze/. ~/ros2_ws/src/tb3_maze/
cd ~/ros2_ws && colcon build --packages-select tb3_maze && source install/setup.bash
```

| 폴더 | 내용 |
|---|---|
| `tb3_maze/` | 수정 코드: 레벨 1·2·3 `path_follower_humble.py`, 레벨 4 노드 6 개, `setup.py`, `slam/floor_slam_2d.lua` |
| `lv4_final_1213_1946/` | 레벨 4 고정 코드 복사본 (README.txt 에 들어간 수정 목록) |
| `기록/` | 레벨 1·2·3 기록, 레벨 4 주행 기록 · 작업 기록 · 초록 도착 기록표 |
| `스크립트/lv4_tests/` | 레벨 4 실행(`lv4_run3.sh`) · 여러 판 자동(`lv4_until.sh`) · 2D 회귀 시험(`regress/`) · 시험 월드 |
| `스크립트/lv123_tests/` | 레벨 1·2·3 실행 · 반복 시험 |

## 기록 (시뮬레이션 시간)
- 레벨 1 26.7 s · 레벨 2 23.2 s · 레벨 3 57.8 s (3회 평균, 충돌 0)
- 레벨 4 (5층 초록 출구 도착): 최고 1057.4 s, 고정 코드 최고 1063.6 s

## 레벨 4 실행
```
cd 스크립트/lv4_tests     # 스크립트 안의 /home/kumoh 경로를 자기 홈으로
ROS_DOMAIN_ID_RUN=87 GZ_PORT=23461 EXARGS='-p use_vwalls:=false -p t_unknown_w:=3.0 -p f1_frontier:=true -p near_deadend:=3.0' STOP_FLOOR=5 STOP_EXTRA=0 bash lv4_run3.sh 14400
GAZEBO_MASTER_URI=http://127.0.0.1:23461 gzclient      # 다른 터미널: 화면 보기
```
주행 로그(bag 포함 21 GB)는 저장소에 없음 (USB 백업).
