# 레벨 4 (입체 미로) 작업 기록 — 2026-12-10

ROS 자율주행 과목 대회 tb3_maze **레벨 4 (최상급, 최종 평가용)** 준비 작업 기록.

## 0. 전제 · 규칙 메모
- 배포본: `tb3_maze_학생용.zip` → `~/ros2_26/student/tb3_maze/` 에 압축 해제
  - (`tb3_maze_student.zip` 은 이전 버전, `~/ros2_26/tb3_maze/` 에 풀려 있음. 레벨 4 없음)
- 교수님 지시: **층별로 미로 구조를 파악하지 말 것** / **속도 제한 없음**
- README 금지 사항(실격): 시뮬레이터에서 위치·지도 얻기(`/gazebo/*`), 순간이동, 모델 추가, **월드 파일 읽기**, `/scan_raw` 구독
  - 쓸 수 있는 것: `/scan`, `/odom`, `/imu`, 카메라, `/cmd_vel`
- 주의: 교수님 지시를 듣기 전, 연습 월드 파일(`maze_tower_student.world`)을 스크립트로 일부 파싱한 적이 있음 → 즉시 중단, 분석 스크립트 삭제, 결과는 사용하지 않음
- 확인 필요: 배포된 `maze_judge.py` 에는 아직 `max_speed`(0.30 m/s 초과 1초 이상 → 부정 의심) 감시가 있음 → 평가 심판에서 꺼지는지 교수님께 확인

## 1. 레벨 4 요약 (README · 제공 코드 기준)
- 1층 미로 밖에서 출발 → 경사로로 층 이동 → 맨 위층 출구 탈출, 제한 1800초, **층마다 SLAM 지도 제출**
- 맨 위층만 보이고 아래층은 LiDAR 에만 잡힘, 함정은 알림 없이 출발점으로 순간이동
- 레벨 4 로봇 (`lv4_robot.py`): odom 은 바퀴 계산(z=0), 바퀴 지름 +0.8% · 간격 −0.8% 오차, LiDAR 잡음 σ=0.03
- `scan_degrade.py`: 광선 2% 빠짐, 스캔 1% 확률로 10~40° 부채꼴 통째 빠짐
- 경사로 끝에서 10~25초 흔들림 (실측 약 29초)
- launch 코드상 평가 때 열린 출구엔 초록 표시, 닫힌 출구엔 회색 문

## 2. 만든 파일
| 파일 | 내용 |
|---|---|
| `student/tb3_maze/tb3_maze/floor_detector.py` | IMU + odom 으로 경사로 감지 · 층 세기 |
| `student/tb3_maze/tb3_maze/floor_slam.py` | 층마다 cartographer 새로 켜고 층별 지도 저장 |
| `student/tb3_maze/slam/floor_slam_2d.lua` | cartographer 설정 (turtlebot3_lds_2d.lua 기반) |
| `student/tb3_maze/setup.py` | 실행 항목 `floor_detector`, `floor_slam` + `slam/*.lua` 설치 추가 |
| `student/tb3_maze/...` → **이제 원본은 `~/ros2_ws/src/tb3_maze/`** | 7장 참고. 이후 수정은 ros2_ws 쪽에만 |
| `~/ros2_ws/src/tb3_maze/tb3_maze/trap_detector.py` | LiDAR 로 함정(출발점 순간이동) 감지 |
| `~/ros2_ws/src/tb3_maze/tb3_maze/lv4_explorer.py` | 스스로 움직이는 탐색 노드 |
| `lv4_tests/` | 아래 테스트 스크립트 · 시험 월드 · 결과 이미지 사본, `lv4_run.sh` (레벨 4 주행 + 기록) |

### 2-1. floor_detector
```bash
ros2 run tb3_maze floor_detector --ros-args -p use_sim_time:=true
```
- IMU 쿼터니언 → 앞 방향 수직 성분 `fz` (오르막 +), 기울기 `tilt`
- `tilt > tilt_on_deg(4°)` 이면 경사로 시작, `< tilt_off_deg(2°)` 가 `end_hold(0.5s)` 이어지면 끝
- 구간 동안 `dz = ∫ v·fz dt` (v = odom 바퀴 속도) → `|dz| ≥ min_climb(0.10 m)` 이면 층 ±1
  - 흔들림(v≈0) · 올랐다 되돌아옴 · 후진 오르막 모두 올바르게 처리
- 기울기 · 각속도가 `settle_hold(1.5s)` 잠잠하면 `settled=True`
- IMU 에 자세가 없으면 가속도(중력)로 대체 계산
- 발행: `/floor`(Int32, transient_local), `/imu_settled`(Bool), `/floor_status`(String JSON)
- 구독: `/imu`, `/odom`, `/floor_reset`(Int32, 함정 등으로 층 강제 지정)
- 파라미터: `initial_floor, tilt_on_deg, tilt_off_deg, end_hold, min_climb, floor_height, settle_hold, settle_gyro, accel_alpha`

### 2-2. floor_slam
```bash
ros2 run tb3_maze floor_slam --ros-args -p use_sim_time:=true -p team:=3팀 -p maze:=tower
ros2 service call /floor_slam/save_now std_srvs/srv/Trigger     # 수동 저장
```
- `/floor` 변화 → cartographer 끔 → `/imu_settled` 후 `start_delay(1s)` → 새 층용으로 다시 켬
  - odom z 가 늘 0 이라 한 지도에 그리면 층이 겹치므로 층마다 새로 시작
- settled 상태의 `/map` 만 `save_period(5s)` 마다 저장 → 경사로 직전의 깨끗한 지도가 남음
- 저장: `~/maze_submit/<team>_<maze>_<N>층.pgm/.yaml` (save_map 과 같은 형식)
  - 같은 층 재방문 시 `_<N>층_방문k` 따로 저장, `<N>층` 은 가장 넓게 그린 지도 유지
- Ctrl+C / SIGTERM → 마지막 지도 저장 후 cartographer 정리
- cartographer 로그: `~/.ros/floor_slam/<N>층_방문k_{slam,grid}.log`

### 2-3. trap_detector (함정 감지)
```bash
ros2 run tb3_maze trap_detector --ros-args -p use_sim_time:=true    # 로봇이 움직이기 전에 켜기
ros2 service call /trap_detector/capture_start std_srvs/srv/Trigger  # 출발 기준 스캔 다시 잡기
```
- 함정은 알림 없이 **처음 출발 자세로 순간이동** → 바퀴 odom 은 모르지만 LiDAR 는 앎
- ① 시작할 때 멈춰 있는 동안 스캔 `ref_count(5)` 장을 '출발점 모양'으로 저장
- ② 매 스캔: 앞 스캔을 odom 이동량만큼 옮겨 겹침 비율 계산 (격자 0.05 m, 허용 `tol` 0.10 m). 정상 주행은 0.85 이상
- ③ 판정
  - 겹침 < `jump_thresh(0.45)` 이고 출발점 겹침 ≥ `start_thresh(0.70)` → 함정
  - 겹침 < `soft_thresh(0.70)` 이고 출발점 겹침 ≥ `start_strong(0.85)` → 함정 (격자 미로에서 벽이 우연히 겹쳐 0.4~0.5 가 나올 수 있어서 추가)
  - 튀었는데 출발점과 다름 → 경고만, 함정 아님
  - `/imu_settled` 가 False(경사로 · 흔들림)면 판정 안 함, 한 번 잡으면 `cooldown(3s)`
- ④ 함정이면: 튀기 직전 위치(map 좌표, 없으면 odom) 기록 → `/trap_event`(1건), `/traps`(목록, transient_local)
  → `/floor_reset` 에 `start_floor(1)` 발행 → floor_detector 층 1로
- floor_slam 연동 (floor_slam 수정): `/trap_event` 받으면 최근 지도 중 `t_before` 이전 것으로 되돌려 저장하고 SLAM 끔,
  `trap_hold(2.5s)` 뒤 다시 켬 (층이 같아도 지도가 끊겼으므로 재시작 → `_방문k` 파일)

### 2-4. lv4_explorer (자율 주행)
```bash
ros2 run tb3_maze lv4_explorer --ros-args -p use_sim_time:=true   # floor_detector · floor_slam · trap_detector 와 함께
```
- 쓰는 것: `/scan`, `/odom`, `/imu` + 다른 노드의 `/floor`, `/traps`, `/trap_event`, TF map→base_footprint. 내는 것: `/cmd_vel`, `/explorer/status`
- 상태: WAIT(시작 3초 · 함정 뒤) / SEEK(주변에 벽 없음 → 가장 가까운 벽으로) / FOLLOW(오른손 벽 따라가기) / TURN / CORNER / RAMP / CALM
- 거리: 구간 최솟값 대신 10 백분위 (잡음에 강하게). 구간이 통째로 비면 `hold_time(0.6s)` 동안만 이전 값, 그 뒤엔 '없음'
- 경사로(기울기 > 5°): 들어온 방향 유지 + 옆 벽이 보이면 가운데로 / 한쪽만 보이면 들어올 때 거리 유지
- 흔들림(기울기 변화 > 0.35 rad/s): 멈추고 0.06 rad/s 아래로 1.5초 → 다시 출발
- 함정: `/traps` 위치를 같은 층 map 좌표에서 정사각형 가상 벽(반변 0.40 m)으로 스캔에 넣음 → 같은 함정에 다시 안 들어감
- 반복: 같은 칸(0.4 m) · 같은 방향을 3번 지나면 오른손 ↔ 왼손
- 칸 크기 모름: 복도 폭 중앙값 W 로 target 0.38W, front_stop 0.40W, wall_lost target+0.35W 자동 조정
- 안전: 앞쪽 ±70° 에 0.17 m 보다 가까우면 전진 멈추고 그 반대쪽으로 회전
- 막힘: 전진 명령인데 거리값이 3초 그대로면 1.2초 뒤로 + 반대쪽으로 돌기
- 속도 0.22 m/s (교수님: 제한 없음. 단 배포 심판엔 0.30 감시 코드 있음)

## 3. 환경 작업
### 3-1. turtlebot3_simulations 설치 (ROBOTIS e-Manual humble 방식)
```bash
cd ~/turtlebot3_ws/src
git clone -b humble https://github.com/ROBOTIS-GIT/turtlebot3_simulations.git    # a35a56c
cd ~/turtlebot3_ws
colcon build --symlink-install --packages-select turtlebot3_gazebo turtlebot3_fake_node
```
- `turtlebot3_manipulation_gazebo` 는 OpenManipulator 패키지가 없어 제외 (과제에 불필요)
- 기존에 `~/turtlebot3_ws` 에 turtlebot3, turtlebot3_cartographer, navigation2 등은 이미 있었음

### 3-2. Gazebo 땅이 없던 문제 (패키지 문제 아님)
- 증상: gzserver 가 서비스 없이 멈춤 → DB 끄니 로봇이 땅을 뚫고 자유낙하 (기울기 6.8° 로 보임)
- 원인: `~/.bashrc` 에 `source /usr/share/gazebo/setup.sh` 가 없어 `GAZEBO_MODEL_PATH` 가 비어 있음
  → `/usr/share/gazebo-11/models/ground_plane` 을 못 찾고 온라인 DB 에서 받으려 함
- 해결: 테스트 스크립트에 `source /usr/share/gazebo/setup.sh` 추가 → 정상
- `~/.bashrc` 에 `source /usr/share/gazebo/setup.sh` 추가함 (7장 참고)

## 4. 테스트와 결과
테스트는 임시 워크스페이스(scratchpad 의 `ws/`)에 빌드해서 진행, ROS_DOMAIN_ID=89 · 별도 Gazebo 포트 사용.
스크립트 사본은 `~/ros2_26/lv4_tests/` (안의 경로는 scratchpad 기준이라 다시 쓰려면 `S=` 경로 수정 필요).

| # | 테스트 | 스크립트 | 결과 |
|---|---|---|---|
| 1 | FloorTracker 합성 데이터 7종 (오르막·내리막·후진 오르막·올랐다 되돌아옴·흔들림만·경사로 위 정지) | `test_floor.py` | 7/7 통과 |
| 2 | floor_detector 노드 + 가짜 /imu·/odom | (인라인) | 1→2 층 변화, settled 정상 |
| 3 | 가짜 로봇(가상 방 2개, 레이캐스팅 /scan) + floor_detector + floor_slam + 실제 cartographer | `fake_robot.py` | 1층·2층 지도 분리 저장, `/floor_reset 1` 시 `1층_방문2` 생성, 수동 저장 · SIGTERM 정리 정상 |
| 4 | 빈 월드에서 IMU vs Gazebo 실제 자세 비교 | `empty_test2.sh`, `empty_state.world` | IMU = 실제 자세, 평지 기울기 0.3~0.4° |
| 5 | 연습 월드(lv4_env) 미로 밖 평지 + 전체 파이프라인 | `lv4_smoke.sh` | 경사로 오인 없음, cartographer 기동 (주변 벽 없어 지도는 비어 있음) |
| 7 | 함정 판정 합성 데이터 (시험용 미로, LiDAR 잡음 · 빠짐 · 부채꼴 빠짐 30%) | `test_trap.py` | 4/4 통과: 정상 주행 겹침 최소 0.88 / 출발점 순간이동 → 함정 (출발점 겹침 1.00) / 다른 곳으로 튐 → 함정 아님 (0.08) / 출발점 근처 정상 통과 → 끊김 아님 (0.99) |
| 8 | **함정 Gazebo 시험**: 경사로 월드 + 4개 노드, 시험 스크립트가 심판처럼 순간이동 (멈춤 + 0.6 초 동안 4번 옮김) | `trap_test.sh` | 아래 표 |
| 6 | **직접 만든 경사로 월드**(8.5°, 단상 0.3 m) + lv4 로봇 + scan_degrade + 두 노드 | `ramp_test.sh`, `ramp_test.world` | 아래 표 |

테스트 6 상세 (실제 Gazebo 물리):
| 항목 | 결과 |
|---|---|
| 평지 제자리 회전 | 층 1, 기울기 0.3° |
| 경사로 오르기 | 층 1 → 2, 측정 dz +0.34 m (실제 0.30 m), 경사로 길이 2.21 m |
| 꼭대기 흔들림 | 최대 13.9°, settled 까지 28.9초 |
| SLAM | 1층 저장(11.2 m²) → 끔 → 흔들림 후 2층 새로 시작(7.8 m²) |
| 지도 | `lv4_tests/maps.png` — 왼쪽 1층(비탈면이 짧은 벽처럼 찍힘), 오른쪽 2층(1층 벽 섞이지 않음) |

![층별 지도](lv4_tests/maps.png)

테스트 8 상세 (실제 Gazebo 물리, ~/ros2_ws 빌드본):
| 상황 | 결과 |
|---|---|
| 1층 · 2층 정상 주행, 경사로 오르기 | 오탐 0 건 |
| 1층에서 출발점에 다시 놓음 (정렬용) | 함정으로 감지 (앞 스캔 겹침 0.35, 출발점 1.00) — 실제 함정과 같은 동작이라 맞는 판정 |
| ★ 2층에서 출발점으로 순간이동 | 함정 감지 (겹침 0.17, 출발점 1.00), 위치 2층 map (0.29, 0.01). 층 2 → 1, 2층 지도는 튀기 전(7.8 m²) 것으로 저장 후 SLAM 끔 → 1층 방문 3 으로 재시작 |
| ★ 출발점이 아닌 곳으로 순간이동 | "튀었지만 출발점 모양과 다름 (겹침 0.14, 출발점 0.17)" → 함정 아님 |
| 저장 파일 | `1층`, `1층_방문2`, `1층_방문3`, `2층` (1층 대표 파일은 가장 넓은 방문 1 지도 유지) |

테스트 9 — 2D 빠른 시험기 (`sim2d.py` + `run2d.sh`, 무작위 미로 · 미로 밖 출발 · Lv4 LiDAR 잡음/빠짐 · odom 오차 · 시간 4배속):
| 미로 | 칸 | 결과 |
|---|---|---|
| 5×5 (seed 1) | 0.8 | 탈출 65 s, 충돌 0 (고치기 전: 437 s → 실패) |
| 6×6 (2) / 8×8 (3) / 10×10 (7) | 0.8 | 탈출 60 / 95~98 / 85 s, 충돌 0 |
| 6×6 (4) / 8×8 (6) | 0.6 | 탈출 49 / 140 s, 충돌 0 |
| 6×6 (5) | 1.0 | 탈출 168 s, 충돌 0 |

## 5. 중간에 고친 것
- floor_slam: 백그라운드 실행 등으로 SIGINT 가 무시된 상태면 종료 시 cartographer 가 남던 문제
  → SIGINT/SIGTERM 핸들러 추가, 자식 프로세스는 시그널 기본값으로 실행
- floor_slam: 알아낸 칸이 0 인 빈 지도는 저장 안 함
- lua: `missing_data_ray_length` 주석 정정 — cartographer_ros 는 range 밖(inf) 값을 버려서 LiDAR 빠짐이 빈 공간으로 그려지지 않음 → 원본과 같은 3.0 으로

- explorer: 너무 가까워 전진을 멈출 때 회전값이 0 근처면 멈춰 버림 → 가까운 것 반대쪽으로 제자리 회전
- explorer: FOLLOW ↔ CORNER 가 wall_lost 근처에서 떨림 → CORNER→FOLLOW 는 0.85×wall_lost 로 (히스테리시스)
- explorer: 빈 구간의 이전 값을 '영원히' 유지해서 미로 밖 빈 곳으로 직진해 버림 → hold_time 0.6 s 로 제한
- explorer: 경사로 꼭대기에서 LiDAR 가 옆 벽보다 높아져 벽이 안 보임 → 방향만 유지하다 옆으로 밀려 벽에 끼임 (임시 시험 월드에서 확인)
  → 한쪽 벽만 보여도 쓰기 + 막힘 감지 · 물러나기 추가
- 사용자 지시로 별도 시험 미로 만들기는 중단, 이후엔 레벨 4 연습 환경에서 주행하며 고침 → `lv4_주행기록.md`

## 6. 알아 둘 점
- 층 변화 발표는 흔들림이 끝난 뒤(오르기 시작 후 약 30초)에 나옴 — 흔들리는 동안은 어차피 정지해야 함
- 층마다 지도 원점·방향 = 그 층에서 SLAM 을 켠 순간의 로봇 자세
- 연습 월드에서 경사로를 지나며 로그의 dz 를 보고 `min_climb`(층 높이의 절반쯤) · `floor_height` 조정 권장 (로봇 센서로 잰 값이므로 규칙상 문제 없음)
- 함정 위치는 그 층 지도(map) 좌표. 층 지도 원점 = 그 층에서 SLAM 을 켠 자세라서, 같은 경사로로 다시 올라오면 거의 같은 좌표계가 됨 (다른 경로로 오면 어긋남)
- 함정이 아닌 이유로 위치가 튀면(평가에선 없어야 함) SLAM 은 재시작하지 않음
- 테스트 중 `pkill -f` 패턴이 테스트 셸 자신의 명령줄과 겹쳐 셸이 죽는 일이 있었음 → 스크립트 파일로 분리해서 해결

## 7. 남은 일
- [x] `student/tb3_maze` 를 `~/ros2_ws/src/tb3_maze` 로 복사, `~/ros2_ws` 최상위에서 `colcon build --packages-select tb3_maze` 성공 (floor_detector · floor_slam 실행 항목 확인)
- [x] `~/.bashrc` 끝에 `source /usr/share/gazebo/setup.sh` 추가 (백업: `~/.bashrc.bak_20261210`)
- [x] `~/.bashrc` 끝에 `source ~/ros2_ws/install/setup.bash` 추가
- [ ] 평가 심판의 속도 감시(`max_speed`) 여부 교수님께 확인
- [x] 함정(순간이동) 감지 로직 → `/floor_reset` · floor_slam 연동 (trap_detector)
- [~] 탐색 알고리즘: lv4_explorer 1차 완성, 레벨 4 연습 환경에서 주행하며 고치는 중 (`lv4_주행기록.md`)
- [ ] 맨 위층 카메라로 빨간 함정 · 초록 출구 인식
