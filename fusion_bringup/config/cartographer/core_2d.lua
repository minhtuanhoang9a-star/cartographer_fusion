-- Lop 0 + Lop 1: cau hinh nen dung chung cho moi kich ban Cartographer 2D.
--
-- File nay include cac mac dinh cua Cartographer (Lop 0) va khai bao:
--   * khung toa do (map / tracking / published / odom),
--   * mot cam bien LiDAR 2D,
--   * tham so TRAJECTORY_BUILDER_2D va POSE_GRAPH,
--   * khoi tham so visual fusion mac dinh (TAT).
--
-- Chi entrypoint cartographer_2d_fusion.lua duoc phep include file nay.
-- Cac manh ghep Lop 2 chi sua truc tiep cac bang global da tao san.

include "map_builder.lua"
include "trajectory_builder.lua"

MAP_BUILDER.use_trajectory_builder_2d = true
MAP_BUILDER.use_trajectory_builder_3d = false

options = {
  map_builder = MAP_BUILDER,
  trajectory_builder = TRAJECTORY_BUILDER,

  -- Khung toa do.
  map_frame = "map",
  tracking_frame = "base_link",
  published_frame = "base_link",
  odom_frame = "odom",
  provide_odom_frame = true,
  publish_frame_projected_to_2d = false,
  use_pose_extrapolator = true,

  -- Cam bien.
  use_odometry = false,
  use_nav_sat = false,
  use_landmarks = false,
  num_laser_scans = 1,
  num_multi_echo_laser_scans = 0,
  num_subdivisions_per_laser_scan = 1,
  num_point_clouds = 0,

  -- Chu ky publish.
  lookup_transform_timeout_sec = 0.2,
  submap_publish_period_sec = 0.3,
  pose_publish_period_sec = 5e-3,
  trajectory_publish_period_sec = 30e-3,

  -- Ti le lay mau.
  rangefinder_sampling_ratio = 1.,
  odometry_sampling_ratio = 1.,
  fixed_frame_pose_sampling_ratio = 1.,
  imu_sampling_ratio = 1.,
  landmarks_sampling_ratio = 1.,
}

-- Tham so LiDAR 2D (khop voi mo phong: min 0.10 m, max 12.0 m).
TRAJECTORY_BUILDER_2D.use_imu_data = false
TRAJECTORY_BUILDER_2D.min_range = 0.1
TRAJECTORY_BUILDER_2D.max_range = 12.0
TRAJECTORY_BUILDER_2D.missing_data_ray_length = 1.0
TRAJECTORY_BUILDER_2D.submaps.num_range_data = 90
TRAJECTORY_BUILDER_2D.use_online_correlative_scan_matching = true
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.linear_search_window = 0.1
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.angular_search_window = math.rad(20.)
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.translation_delta_cost_weight = 10.
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.rotation_delta_cost_weight = 1e-1

-- Tham so pose graph.
POSE_GRAPH.optimize_every_n_nodes = 90
POSE_GRAPH.optimization_problem.huber_scale = 1e2
POSE_GRAPH.constraint_builder.min_score = 0.65

-- Khoi visual fusion mac dinh: TAT. Cac manh ghep Lop 2 se bat/tinh chinh.
-- Cac key nay phai luon ton tai vi Create...Options() cua Cartographer doc
-- chung cho moi cau hinh (neu thieu, Lua loader se CHECK-fail).
POSE_GRAPH.optimization_problem.use_visual_constraints = false
POSE_GRAPH.optimization_problem.visual_sequential_translation_weight = 1e4
POSE_GRAPH.optimization_problem.visual_sequential_rotation_weight = 1e4
POSE_GRAPH.optimization_problem.visual_loop_translation_weight = 1e4
POSE_GRAPH.optimization_problem.visual_loop_rotation_weight = 1e4

POSE_GRAPH.visual_loop_closure_mode = "DISABLED"

POSE_GRAPH.constraint_builder.visual_guided_linear_search_window = 1.0
POSE_GRAPH.constraint_builder.visual_guided_angular_search_window = math.rad(15.0)
