// Start Modify
/**
 * Pure C++ port used by ORB-SLAM3 to export visual constraints to any
 * consumer (e.g. the ROS 2 wrapper). It must not depend on ROS.
 */
#pragma once

#include <cstdint>

#include "sophus/se3.hpp"

namespace ORB_SLAM3 {

// Relative pose T_{Ki, Kj} = T_{Ki, W} * T_{W, Kj} expressed in the keyframe
// i camera frame.
struct RawVisualConstraint {
  double stamp_i = 0.;
  double stamp_j = 0.;
  std::uint64_t kf_id_i = 0;
  std::uint64_t kf_id_j = 0;
  std::uint64_t map_id = 0;
  Sophus::SE3f T_ki_kj;
  bool is_loop = false;
  std::uint32_t covisible_points = 0;
  std::uint32_t sim3_inliers = 0;
};

// Implementations are called directly from the LocalMapping / LoopClosing
// threads, so they must only enqueue work and never block on heavy IO.
class VisualConstraintObserver {
 public:
  virtual ~VisualConstraintObserver() = default;
  virtual void OnVisualConstraint(const RawVisualConstraint& constraint) = 0;
};

}  // namespace ORB_SLAM3
// End Modify
