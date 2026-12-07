// Start Modify
#include "cartographer/mapping/internal/optimization/cost_functions/visual_constraint_cost_function_2d.h"

#include <algorithm>
#include <array>

#include "cartographer/common/math.h"
#include "cartographer/mapping/internal/optimization/cost_functions/cost_helpers.h"
#include "ceres/dynamic_autodiff_cost_function.h"
#include "glog/logging.h"

namespace cartographer {
namespace mapping {
namespace optimization {
namespace {

class VisualConstraintCostFunction2D {
 public:
  VisualConstraintCostFunction2D(
      const transform::Rigid2d& observed_relative_pose,
      const double translation_weight, const double rotation_weight,
      const VisualInterpolation& interpolation_i,
      const VisualInterpolation& interpolation_j)
      : observed_relative_pose_(observed_relative_pose),
        translation_weight_(translation_weight),
        rotation_weight_(rotation_weight),
        interpolation_i_(interpolation_i),
        interpolation_j_(interpolation_j) {}

  template <typename T>
  bool operator()(T const* const* parameters, T* residuals) const {
    T pose_i[3];
    T pose_j[3];
    InterpolatePose(parameters, interpolation_i_, pose_i);
    InterpolatePose(parameters, interpolation_j_, pose_j);

    const std::array<T, 3> error = ScaleError(
        ComputeUnscaledError(observed_relative_pose_, pose_i, pose_j),
        translation_weight_, rotation_weight_);
    std::copy(error.begin(), error.end(), residuals);
    return true;
  }

 private:
  template <typename T>
  static void InterpolatePose(T const* const* parameters,
                              const VisualInterpolation& interpolation,
                              T* pose) {
    const T* const first = parameters[interpolation.first];
    const T* const second = parameters[interpolation.second];
    pose[0] = first[0] + T(interpolation.alpha) * (second[0] - first[0]);
    pose[1] = first[1] + T(interpolation.alpha) * (second[1] - first[1]);
    pose[2] =
        first[2] +
        T(interpolation.alpha) *
            common::NormalizeAngleDifference(second[2] - first[2]);
  }

  const transform::Rigid2d observed_relative_pose_;
  const double translation_weight_;
  const double rotation_weight_;
  const VisualInterpolation interpolation_i_;
  const VisualInterpolation interpolation_j_;
};

}  // namespace

ceres::CostFunction* CreateVisualConstraintCostFunction2D(
    const transform::Rigid2d& observed_relative_pose,
    const double translation_weight, const double rotation_weight,
    const int num_parameter_blocks,
    const VisualInterpolation& interpolation_i,
    const VisualInterpolation& interpolation_j) {
  CHECK_GE(num_parameter_blocks, 2);
  CHECK_LE(num_parameter_blocks, 4);

  CHECK_LT(interpolation_i.first, num_parameter_blocks);
  CHECK_LT(interpolation_i.second, num_parameter_blocks);
  CHECK_LT(interpolation_j.first, num_parameter_blocks);
  CHECK_LT(interpolation_j.second, num_parameter_blocks);
  CHECK_NE(interpolation_i.first, interpolation_i.second);
  CHECK_NE(interpolation_j.first, interpolation_j.second);

  auto* cost_function =
      new ceres::DynamicAutoDiffCostFunction<VisualConstraintCostFunction2D,
                                             4>(
          new VisualConstraintCostFunction2D(
              observed_relative_pose, translation_weight, rotation_weight,
              interpolation_i, interpolation_j));
  cost_function->SetNumResiduals(3);
  for (int i = 0; i < num_parameter_blocks; ++i) {
    cost_function->AddParameterBlock(3);
  }
  return cost_function;
}

}  // namespace optimization
}  // namespace mapping
}  // namespace cartographer
// End Modify
