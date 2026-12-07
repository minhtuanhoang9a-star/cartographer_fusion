// Start Modify
#ifndef CARTOGRAPHER_MAPPING_INTERNAL_OPTIMIZATION_COST_FUNCTIONS_VISUAL_CONSTRAINT_COST_FUNCTION_2D_H_
#define CARTOGRAPHER_MAPPING_INTERNAL_OPTIMIZATION_COST_FUNCTIONS_VISUAL_CONSTRAINT_COST_FUNCTION_2D_H_

#include "cartographer/transform/rigid_transform.h"
#include "ceres/cost_function.h"

namespace cartographer {
namespace mapping {
namespace optimization {

// Describes how an interpolated pose is computed from the parameter blocks
// passed to a visual constraint residual. 'first' and 'second' index into the
// distinct node blocks owned by the residual, while 'alpha' is the linear
// interpolation factor in [0, 1].
struct VisualInterpolation {
  int first = 0;
  int second = 0;
  double alpha = 0.;
};

// Creates a 3-residual cost function that constrains the relative pose between
// two interpolated node poses to 'observed_relative_pose'. The caller must pass
// exactly 'num_parameter_blocks' distinct node poses (2 to 4) to
// ceres::Problem::AddResidualBlock, in the order referenced by the
// 'VisualInterpolation' descriptors.
ceres::CostFunction* CreateVisualConstraintCostFunction2D(
    const transform::Rigid2d& observed_relative_pose,
    double translation_weight, double rotation_weight,
    int num_parameter_blocks, const VisualInterpolation& interpolation_i,
    const VisualInterpolation& interpolation_j);

}  // namespace optimization
}  // namespace mapping
}  // namespace cartographer

#endif  // CARTOGRAPHER_MAPPING_INTERNAL_OPTIMIZATION_COST_FUNCTIONS_VISUAL_CONSTRAINT_COST_FUNCTION_2D_H_
// End Modify
