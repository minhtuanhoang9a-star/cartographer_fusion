-- Lop 3: entrypoint duy nhat duoc truyen cho cartographer_node.
--
-- Chon kich ban bang bien moi truong FUSION_MODE (launch common/cartographer.launch.py
-- set bien nay tu tham so mode). Cac gia tri hop le:
--
--   lidar_only | baseline : lidar_only_2d.lua          (baseline doi chung)
--   dry_run              : visual_constraint.lua, trong so = 0
--   sequential           : visual_constraint.lua       (visual, khong loop)
--   5a                   : visual_constraint.lua + loop_5a_direct.lua
--   5b                   : visual_constraint.lua + loop_5b_guided.lua
--
-- Quy uoc: chi file nay duoc include core_2d.lua; cac manh ghep Lop 2 khong
-- include lan nhau.

local mode = string.lower(os.getenv("FUSION_MODE") or "lidar_only")

include "core_2d.lua"

if mode == "lidar_only" or mode == "baseline" then
  include "lidar_only_2d.lua"
elseif mode == "dry_run" then
  include "visual_constraint.lua"
  -- Dry-run: nhan constraint nhung khong keo quy dao.
  POSE_GRAPH.optimization_problem.visual_sequential_translation_weight = 0.
  POSE_GRAPH.optimization_problem.visual_sequential_rotation_weight = 0.
  POSE_GRAPH.optimization_problem.visual_loop_translation_weight = 0.
  POSE_GRAPH.optimization_problem.visual_loop_rotation_weight = 0.
elseif mode == "sequential" then
  include "visual_constraint.lua"
elseif mode == "5a" then
  include "visual_constraint.lua"
  include "loop_5a_direct.lua"
elseif mode == "5b" then
  include "visual_constraint.lua"
  include "loop_5b_guided.lua"
else
  error(
    "Unknown FUSION_MODE '" .. tostring(mode)
      .. "'. Expected: lidar_only, baseline, dry_run, sequential, 5a or 5b."
  )
end

return options
