include "map_builder.lua"
include "trajectory_builder.lua"

POSE_GRAPH.optimization_problem.use_visual_constraints = true
POSE_GRAPH.optimization_problem.visual_sequential_translation_weight = 1e4
POSE_GRAPH.optimization_problem.visual_sequential_rotation_weight = 1e4
POSE_GRAPH.visual_loop_closure_mode = "DIRECT_4WAY_5A"

return {
  map_builder = MAP_BUILDER,
  trajectory_builder = TRAJECTORY_BUILDER,
}
