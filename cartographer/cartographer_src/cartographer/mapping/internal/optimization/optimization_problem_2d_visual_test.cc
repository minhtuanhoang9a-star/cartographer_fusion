// Start Modify
#include "cartographer/mapping/internal/optimization/optimization_problem_2d.h"

#include <array>
#include <vector>

#include "Eigen/Geometry"
#include "cartographer/common/time.h"
#include "cartographer/transform/rigid_transform.h"
#include "gtest/gtest.h"

namespace cartographer {
namespace mapping {
namespace optimization {
namespace {

using ::cartographer::transform::Rigid2d;

common::Time TimeFromSeconds(const double seconds) {
  return common::Time() + common::FromSeconds(seconds);
}

NodeSpec2D MakeNode(const double seconds) {
  return NodeSpec2D{TimeFromSeconds(seconds), Rigid2d(), Rigid2d(),
                    Eigen::Quaterniond::Identity()};
}

class ResolveNodeBracketTest : public ::testing::Test {
 protected:
  void SetUp() override {
    node_ids_.push_back(node_data_.Append(0, MakeNode(1.)));
    node_ids_.push_back(node_data_.Append(0, MakeNode(2.)));
    node_ids_.push_back(node_data_.Append(0, MakeNode(3.)));
  }

  MapById<NodeId, NodeSpec2D> node_data_;
  std::vector<NodeId> node_ids_;
};

TEST_F(ResolveNodeBracketTest, InterpolatesBetweenNodes) {
  OptimizationProblem2D::NodeBracket bracket;
  ASSERT_TRUE(OptimizationProblem2D::ResolveNodeBracket(
      node_data_, 0, TimeFromSeconds(1.5), &bracket));
  EXPECT_EQ(node_ids_[0], bracket.first);
  EXPECT_EQ(node_ids_[1], bracket.second);
  EXPECT_NEAR(0.5, bracket.alpha, 1e-9);
}

TEST_F(ResolveNodeBracketTest, UsesNextNodeForExactFirstNode) {
  OptimizationProblem2D::NodeBracket bracket;
  ASSERT_TRUE(OptimizationProblem2D::ResolveNodeBracket(
      node_data_, 0, TimeFromSeconds(1.), &bracket));
  EXPECT_EQ(node_ids_[0], bracket.first);
  EXPECT_EQ(node_ids_[1], bracket.second);
  EXPECT_NEAR(0., bracket.alpha, 1e-9);
}

TEST_F(ResolveNodeBracketTest, UsesPreviousNodeForExactLastNode) {
  OptimizationProblem2D::NodeBracket bracket;
  ASSERT_TRUE(OptimizationProblem2D::ResolveNodeBracket(
      node_data_, 0, TimeFromSeconds(3.), &bracket));
  EXPECT_EQ(node_ids_[1], bracket.first);
  EXPECT_EQ(node_ids_[2], bracket.second);
  EXPECT_NEAR(1., bracket.alpha, 1e-9);
}

TEST_F(ResolveNodeBracketTest, UsesNextNodeForExactMiddleNode) {
  OptimizationProblem2D::NodeBracket bracket;
  ASSERT_TRUE(OptimizationProblem2D::ResolveNodeBracket(
      node_data_, 0, TimeFromSeconds(2.), &bracket));
  EXPECT_EQ(node_ids_[1], bracket.first);
  EXPECT_EQ(node_ids_[2], bracket.second);
  EXPECT_NEAR(0., bracket.alpha, 1e-9);
}

TEST_F(ResolveNodeBracketTest, FailsAfterLastNode) {
  OptimizationProblem2D::NodeBracket bracket;
  EXPECT_FALSE(OptimizationProblem2D::ResolveNodeBracket(
      node_data_, 0, TimeFromSeconds(4.), &bracket));
}

TEST_F(ResolveNodeBracketTest, FailsBeforeFirstNode) {
  OptimizationProblem2D::NodeBracket bracket;
  EXPECT_FALSE(OptimizationProblem2D::ResolveNodeBracket(
      node_data_, 0, TimeFromSeconds(0.5), &bracket));
}

TEST_F(ResolveNodeBracketTest, FailsForUnknownTrajectory) {
  OptimizationProblem2D::NodeBracket bracket;
  EXPECT_FALSE(OptimizationProblem2D::ResolveNodeBracket(
      node_data_, 1, TimeFromSeconds(1.5), &bracket));
}

class VisualConstraintOptimizationTest : public ::testing::Test {
 protected:
  optimization::proto::OptimizationProblemOptions MakeOptions(
      const bool use_visual_constraints,
      const double visual_translation_weight) const {
    optimization::proto::OptimizationProblemOptions options;
    options.set_use_visual_constraints(use_visual_constraints);
    options.set_visual_sequential_translation_weight(
        visual_translation_weight);
    options.set_visual_sequential_rotation_weight(visual_translation_weight);
    options.set_local_slam_pose_translation_weight(1.);
    options.set_local_slam_pose_rotation_weight(1.);
    options.set_odometry_translation_weight(1.);
    options.set_odometry_rotation_weight(1.);
    options.set_huber_scale(1e2);
    options.mutable_ceres_solver_options()->set_max_num_iterations(50);
    options.mutable_ceres_solver_options()->set_num_threads(1);
    return options;
  }

  void AddNodes(OptimizationProblem2D* problem) const {
    problem->AddSubmap(0, Rigid2d());
    for (int index = 0; index < 4; ++index) {
      problem->AddTrajectoryNode(0, MakeNode(static_cast<double>(index)));
    }
  }

  std::vector<OptimizationProblem2D::Constraint> AnchorSubmapToFirstNode()
      const {
    return {OptimizationProblem2D::Constraint{
        SubmapId(0, 0), NodeId(0, 0),
        OptimizationProblem2D::Constraint::Pose{
            transform::Rigid3d::Identity(), 1e6, 1e6},
        OptimizationProblem2D::Constraint::INTRA_SUBMAP}};
  }

  sensor::VisualConstraintData MakeVisualConstraint(
      const sensor::VisualConstraintType type) const {
    sensor::VisualConstraintData constraint;
    constraint.stamp_i = TimeFromSeconds(1.);
    constraint.stamp_j = TimeFromSeconds(2.);
    constraint.keyframe_id_i = 0;
    constraint.keyframe_id_j = 1;
    constraint.relative_pose_2d = Rigid2d({1., 0.}, 0.);
    constraint.type = type;
    return constraint;
  }

  double NodeDistance(const OptimizationProblem2D& problem,
                      const NodeId& first, const NodeId& second) const {
    return (problem.node_data().at(second).global_pose_2d.translation() -
            problem.node_data().at(first).global_pose_2d.translation())
        .norm();
  }
};

TEST_F(VisualConstraintOptimizationTest, AppliesSequentialConstraint) {
  OptimizationProblem2D problem(MakeOptions(true, 1e4));
  AddNodes(&problem);
  problem.AddVisualConstraintData(
      0, MakeVisualConstraint(sensor::VisualConstraintType::kSequential));

  problem.Solve(AnchorSubmapToFirstNode(), {}, {});

  EXPECT_GT(NodeDistance(problem, NodeId(0, 1), NodeId(0, 2)), 0.5);
}

TEST_F(VisualConstraintOptimizationTest, SkipsConstraintWhenWeightsAreZero) {
  OptimizationProblem2D problem(MakeOptions(true, 0.));
  AddNodes(&problem);
  problem.AddVisualConstraintData(
      0, MakeVisualConstraint(sensor::VisualConstraintType::kSequential));

  problem.Solve(AnchorSubmapToFirstNode(), {}, {});

  EXPECT_LT(NodeDistance(problem, NodeId(0, 1), NodeId(0, 2)), 0.2);
}

TEST_F(VisualConstraintOptimizationTest, SkipsLoopConstraintForNow) {
  OptimizationProblem2D problem(MakeOptions(true, 1e4));
  AddNodes(&problem);
  problem.AddVisualConstraintData(
      0, MakeVisualConstraint(sensor::VisualConstraintType::kLoopClosure));

  problem.Solve(AnchorSubmapToFirstNode(), {}, {});

  EXPECT_LT(NodeDistance(problem, NodeId(0, 1), NodeId(0, 2)), 0.2);
}

}  // namespace
}  // namespace optimization
}  // namespace mapping
}  // namespace cartographer
// End Modify
