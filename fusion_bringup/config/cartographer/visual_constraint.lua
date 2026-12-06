-- Lop 2: bat dung hop rang buoc thi giac tu ORB-SLAM3.
--
-- Chi bat nhanh visual va dat trong so cho rang buoc sequential. Chien luoc
-- loop closure (5A / 5B) nam trong loop_5a_direct.lua hoac loop_5b_guided.lua.

POSE_GRAPH.optimization_problem.use_visual_constraints = true

POSE_GRAPH.optimization_problem.visual_sequential_translation_weight = 1e4
POSE_GRAPH.optimization_problem.visual_sequential_rotation_weight = 1e4

POSE_GRAPH.optimization_problem.visual_loop_translation_weight = 1e4
POSE_GRAPH.optimization_problem.visual_loop_rotation_weight = 1e4
