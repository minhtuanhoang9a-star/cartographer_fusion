// Start Modify
#include "cartographer/mapping/internal/optimization/cost_functions/visual_constraint_cost_function_2d.h"

#include <array>
#include <cmath>
#include <vector>

#include "cartographer/common/math.h"
#include "cartographer/transform/rigid_transform.h"
#include "ceres/ceres.h"
#include "gtest/gtest.h"

namespace cartographer {
namespace mapping {
namespace optimization {
namespace {

using ::cartographer::transform::Rigid2d;

transform::Rigid2d InterpolatePose(const std::array<double, 3>& first,
                                  const std::array<double, 3>& second,
                                  const double alpha) {
  return transform::Rigid2d(
      {first[0] + alpha * (second[0] - first[0]),
       first[1] + alpha * (second[1] - first[1])},
      first[2] +
          alpha * common::NormalizeAngleDifference(second[2] - first[2]));
}

std::vector<double> EvaluateResiduals(
    std::vector<std::array<double, 3>> nodes,
    const transform::Rigid2d& observed_relative_pose,
    const VisualInterpolation& interpolation_i,
    const VisualInterpolation& interpolation_j) {
  ceres::Problem problem;
  std::vector<double*> parameter_blocks;
  parameter_blocks.reserve(nodes.size());
  for (auto& node : nodes) {
    parameter_blocks.push_back(node.data());
  }

  problem.AddResidualBlock(
      CreateVisualConstraintCostFunction2D(
          observed_relative_pose, 1. /* translation_weight */,
          1. /* rotation_weight */, static_cast<int>(parameter_blocks.size()),
          interpolation_i, interpolation_j),
      nullptr /* loss function */, parameter_blocks);
  for (double* parameter_block : parameter_blocks) {
    problem.SetParameterBlockConstant(parameter_block);
  }

  ceres::Problem::EvaluateOptions evaluate_options;
  evaluate_options.apply_loss_function = false;
  double cost = 0.;
  std::vector<double> residuals;
  problem.Evaluate(evaluate_options, &cost, &residuals, nullptr, nullptr);
  return residuals;
}

TEST(VisualConstraintCostFunction2DTest, ZeroResidualForDisjointBrackets) {
  const std::array<double, 3> node_a = {{0., 0., 0.}};
  const std::array<double, 3> node_b = {{1., 0., 0.}};
  const std::array<double, 3> node_c = {{1., 1., 0.5}};
  const std::array<double, 3> node_d = {{2., 1., 0.5}};

  const VisualInterpolation interpolation_i{0, 1, 0.25};
  const VisualInterpolation interpolation_j{2, 3, 0.5};
  const transform::Rigid2d observed_relative_pose =
      InterpolatePose(node_a, node_b, 0.25).inverse() *
      InterpolatePose(node_c, node_d, 0.5);

  const std::vector<double> residuals = EvaluateResiduals(
      {node_a, node_b, node_c, node_d}, observed_relative_pose,
      interpolation_i, interpolation_j);

  ASSERT_EQ(3u, residuals.size());
  EXPECT_NEAR(0., residuals[0], 1e-9);
  EXPECT_NEAR(0., residuals[1], 1e-9);
  EXPECT_NEAR(0., residuals[2], 1e-9);
}

TEST(VisualConstraintCostFunction2DTest, ZeroResidualForSharedBracket) {
  const std::array<double, 3> node_a = {{0., 0., 0.}};
  const std::array<double, 3> node_b = {{1., 0.2, 0.1}};

  // Both endpoints interpolate inside the same node pair. Ceres forbids
  // duplicate parameter blocks, so this exercises the deduplicated 2-block
  // form.
  const VisualInterpolation interpolation_i{0, 1, 0.2};
  const VisualInterpolation interpolation_j{0, 1, 0.7};
  const transform::Rigid2d observed_relative_pose =
      InterpolatePose(node_a, node_b, 0.2).inverse() *
      InterpolatePose(node_a, node_b, 0.7);

  const std::vector<double> residuals =
      EvaluateResiduals({node_a, node_b}, observed_relative_pose,
                        interpolation_i, interpolation_j);

  ASSERT_EQ(3u, residuals.size());
  EXPECT_NEAR(0., residuals[0], 1e-9);
  EXPECT_NEAR(0., residuals[1], 1e-9);
  EXPECT_NEAR(0., residuals[2], 1e-9);
}

TEST(VisualConstraintCostFunction2DTest, ThreeBlockResidual) {
  const std::array<double, 3> node_a = {{0., 0., 0.}};
  const std::array<double, 3> node_b = {{0., 0., 0.}};
  const std::array<double, 3> node_c = {{0., 0., 0.}};

  const std::vector<double> residuals = EvaluateResiduals(
      {node_a, node_b, node_c}, transform::Rigid2d({1., 0.}, 0.),
      VisualInterpolation{0, 1, 0.}, VisualInterpolation{1, 2, 0.});

  ASSERT_EQ(3u, residuals.size());
  EXPECT_NEAR(1., residuals[0], 1e-9);
}

TEST(VisualConstraintCostFunction2DTest, NonZeroResidualWhenPerturbed) {
  const std::array<double, 3> node_a = {{0., 0., 0.}};
  const std::array<double, 3> node_b = {{1., 0., 0.}};
  const std::array<double, 3> node_c = {{1., 1., 0.5}};
  const std::array<double, 3> node_d = {{2., 1., 0.5}};

  const VisualInterpolation interpolation_i{0, 1, 0.25};
  const VisualInterpolation interpolation_j{2, 3, 0.5};
  const transform::Rigid2d observed_relative_pose =
      InterpolatePose(node_a, node_b, 0.25).inverse() *
      InterpolatePose(node_c, node_d, 0.5) *
      transform::Rigid2d::Translation({0.1, 0.});

  const std::vector<double> residuals = EvaluateResiduals(
      {node_a, node_b, node_c, node_d}, observed_relative_pose,
      interpolation_i, interpolation_j);

  ASSERT_EQ(3u, residuals.size());
  EXPECT_GT(std::abs(residuals[0]) + std::abs(residuals[1]), 1e-3);
}

TEST(VisualConstraintCostFunction2DTest, InterpolatesAcrossAngleWrap) {
  const std::array<double, 3> node_a = {{0., 0., 3.}};
  const std::array<double, 3> node_b = {{0., 0., -3.}};

  const VisualInterpolation interpolation_i{0, 1, 0.};
  const VisualInterpolation interpolation_j{0, 1, 1.};
  const transform::Rigid2d observed_relative_pose =
      InterpolatePose(node_a, node_b, 0.).inverse() *
      InterpolatePose(node_a, node_b, 1.);

  const std::vector<double> residuals =
      EvaluateResiduals({node_a, node_b}, observed_relative_pose,
                        interpolation_i, interpolation_j);

  ASSERT_EQ(3u, residuals.size());
  EXPECT_NEAR(0., residuals[0], 1e-9);
  EXPECT_NEAR(0., residuals[1], 1e-9);
  EXPECT_NEAR(0., residuals[2], 1e-9);
}

}  // namespace
}  // namespace optimization
}  // namespace mapping
}  // namespace cartographer
// End Modify
