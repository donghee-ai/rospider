-- Cartographer 2D (SLAM 지도 따기). cartographer.launch.py가 읽는다.
-- 같은 기록 둘을 재생해 slam_toolbox(87.5%·77.4%)보다 고르게 나왔다 — 정밀도 97.3%·97.8%,
-- 재현율 77% (실험-0022). 입력은 /scan(240°, 0.2 m 안 다리 지움)과 EKF /odom.
include "map_builder.lua"
include "trajectory_builder.lua"

options = {
  map_builder = MAP_BUILDER,
  trajectory_builder = TRAJECTORY_BUILDER,
  map_frame = "map",
  tracking_frame = "base_footprint",
  published_frame = "odom",  -- EKF가 odom→base_footprint를 내고 여기선 map→odom만
  odom_frame = "odom",
  provide_odom_frame = false,
  publish_frame_projected_to_2d = true,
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
local T = TRAJECTORY_BUILDER_2D
T.use_imu_data = false          -- 자이로는 EKF /odom에 이미 들어 있다
T.min_range = 0.2               -- 다리 (laser_filters와 같은 값)
T.max_range = 8.0               -- 몸이 1° 기울면 5.7 m 앞 바닥을 맞는다. 8 m와 12 m가 비슷했다
T.missing_data_ray_length = 3.0
-- 실시간 상관 매칭을 끄면 짧은 구간은 오도메트리 + Ceres 매칭만 쓴다. 다리 오도메트리는
-- 0.1 m 사이 몇 mm라 이쪽이 두 기록 모두 고르게 좋았다 (켜면 정밀도 94~100%, 재현율 67~69%)
T.use_online_correlative_scan_matching = false
T.motion_filter.max_distance_meters = 0.1
T.motion_filter.max_angle_radians = math.rad(3.)
T.motion_filter.max_time_seconds = 10.
T.submaps.num_range_data = 45
POSE_GRAPH.optimize_every_n_nodes = 45
POSE_GRAPH.constraint_builder.min_score = 0.65
POSE_GRAPH.constraint_builder.global_localization_min_score = 0.7
POSE_GRAPH.constraint_builder.fast_correlative_scan_matcher.linear_search_window = 3.
POSE_GRAPH.optimization_problem.odometry_translation_weight = 1e4

return options
