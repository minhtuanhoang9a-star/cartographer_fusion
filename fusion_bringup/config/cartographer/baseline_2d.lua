include "map_builder.lua"
include "trajectory_builder.lua"

POSE_GRAPH.optimization_problem.use_visual_constraints = false
POSE_GRAPH.visual_loop_closure_mode = "DISABLED"

return {
  map_builder = MAP_BUILDER,
  trajectory_builder = TRAJECTORY_BUILDER,
}
