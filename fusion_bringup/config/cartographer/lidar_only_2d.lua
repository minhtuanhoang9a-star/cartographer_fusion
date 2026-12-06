-- Lop 2: che do thuan LiDAR (baseline doi chung).
--
-- Tat hoan toan nhanh visual. Khong include file nao khac; chi sua cac bang
-- global do core_2d.lua tao san.

POSE_GRAPH.optimization_problem.use_visual_constraints = false
POSE_GRAPH.visual_loop_closure_mode = "DISABLED"
