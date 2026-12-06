-- Lop 2: phuong an 5B - camera dan duong, LiDAR xac thuc cua so hep.
--
-- Chi chon file nay khi da include visual_constraint.lua.

POSE_GRAPH.visual_loop_closure_mode = "GUIDED_LIDAR_5B"

POSE_GRAPH.constraint_builder.visual_guided_linear_search_window = 1.0
POSE_GRAPH.constraint_builder.visual_guided_angular_search_window = math.rad(15.0)
