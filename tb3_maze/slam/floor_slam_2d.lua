-- 레벨 4 층별 SLAM (floor_slam 노드가 층마다 cartographer 를 새로 켤 때 씀)
-- turtlebot3_cartographer 의 turtlebot3_lds_2d.lua 를 바탕으로, 레벨 4 로봇(잡음 큰 LiDAR · 값 빠짐 · odom 오차)에 맞춰 조정
include "map_builder.lua"
include "trajectory_builder.lua"

options = {
  map_builder = MAP_BUILDER,
  trajectory_builder = TRAJECTORY_BUILDER,
  map_frame = "map",
  tracking_frame = "imu_link",           -- IMU 를 쓰므로 IMU 기준으로 추적
  published_frame = "odom",
  odom_frame = "odom",
  provide_odom_frame = false,
  publish_frame_projected_to_2d = true,     -- 경사로 근처에서 기울어도 지도는 2D 로
  use_pose_extrapolator = true,
  use_odometry = true,
  use_nav_sat = false,
  use_landmarks = false,
  num_laser_scans = 1,
  num_multi_echo_laser_scans = 0,
  num_subdivisions_per_laser_scan = 1,
  num_point_clouds = 0,
  lookup_transform_timeout_sec = 0.2,
  submap_publish_period_sec = 0.3,
  pose_publish_period_sec = 5e-3,
  trajectory_publish_period_sec = 30e-3,
  rangefinder_sampling_ratio = 1.,
  odometry_sampling_ratio = 1.,
  fixed_frame_pose_sampling_ratio = 1.,
  imu_sampling_ratio = 1.,
  landmarks_sampling_ratio = 1.,
}

MAP_BUILDER.use_trajectory_builder_2d = true

TRAJECTORY_BUILDER_2D.min_range = 0.12
TRAJECTORY_BUILDER_2D.max_range = 3.5
-- cartographer_ros 는 range_min~range_max 밖의 값(inf 포함)을 버리므로, LiDAR 값 빠짐은 지도에 '빈 공간'으로 그려지지 않음
-- (이 값은 max_range 보다 먼 점에만 쓰임. 원본 turtlebot3 설정과 같게 둠)
TRAJECTORY_BUILDER_2D.missing_data_ray_length = 3.
TRAJECTORY_BUILDER_2D.use_imu_data = true       -- 레벨 4 바퀴 간격 오차(−0.8%)로 회전이 틀어져 지도가 겹침 → 자이로로 방향 잡기
TRAJECTORY_BUILDER_2D.use_online_correlative_scan_matching = true  -- odom 보정 오차를 스캔 매칭으로 바로잡기
TRAJECTORY_BUILDER_2D.motion_filter.max_angle_radians = math.rad(0.1)
TRAJECTORY_BUILDER_2D.num_accumulated_range_data = 1
-- 레벨 4 IMU 는 잡음이 아주 작아 방향은 IMU 가 정확 → 스캔 매칭이 회전을 크게 바꾸지 못하게
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.angular_search_window = math.rad(5.)
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.rotation_weight = 400.

POSE_GRAPH.constraint_builder.min_score = 0.8   -- 미로는 비슷한 복도가 반복 → 낮으면 다른 곳끼리 이어 붙여 지도가 접힘 (19~21회차)
POSE_GRAPH.constraint_builder.global_localization_min_score = 0.85
-- 고리 닫기(loop closure) 끔: 미로는 비슷한 복도가 반복돼서 min_score 0.8 · 0.9 로도 다른 곳끼리 이어 붙여 지도가 접힘.
-- 1층 녹화 2개를 다시 재생해 비교 (lv4_slamtune): 끄면 두 녹화 모두 벽이 한 겹으로 깨끗하고 지도 모양도 같음.
-- 한 층은 10~15 분이라 IMU + 스캔 매칭만으로 방향이 충분히 유지됨
POSE_GRAPH.optimize_every_n_nodes = 0

return options
