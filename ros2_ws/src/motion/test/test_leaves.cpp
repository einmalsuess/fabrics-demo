#include <gtest/gtest.h>

#include <casadi/casadi.hpp>
#include <cmath>
#include <string_view>
#include <vector>

#include "motion/leaves.hpp"
#include "motion/panda_kinematics.hpp"

namespace motion {
namespace {

casadi::DM evaluate_leaf(const casadi::SX &expression, const std::vector<casadi::SX> &inputs,
                         const std::vector<casadi::DM> &values) {
  return casadi::Function("evaluate_leaf", inputs, {expression})(values).front();
}

double scalar(const casadi::DM &value) { return static_cast<double>(value); }

bool all_finite(const casadi::DM &value) {
  for (casadi_int index = 0; index < value.numel(); ++index) {
    if (!std::isfinite(static_cast<double>(value(index)))) return false;
  }
  return true;
}

TEST(FabricLeaves, AttractorMatchesFrozenGoldenTerms) {
  const casadi::SX x = casadi::SX::sym("x", 3);
  const casadi::SX xdot = casadi::SX::sym("xdot", 3);
  const casadi::SX weight = casadi::SX::sym("weight");
  const LeafParameters parameters;
  const LeafTerms terms = makeAttractorTerms(x, xdot, weight, parameters);
  const std::vector<casadi::SX> inputs{x, xdot, weight};
  const std::vector<casadi::DM> values{{0.1, -0.05, 0.02}, {-0.03, 0.01, 0.0}, {1.0}};

  const casadi::DM geometry = evaluate_leaf(terms.geometry, inputs, values);
  const casadi::DM metric = evaluate_leaf(terms.metric, inputs, values);
  const casadi::DM force = evaluate_leaf(terms.force, inputs, values);
  EXPECT_NEAR(scalar(geometry(0)), 42.94780187556305, 1e-9);
  EXPECT_NEAR(scalar(geometry(1)), -21.473900937781526, 1e-9);
  EXPECT_NEAR(scalar(geometry(2)), 8.58956037511261, 1e-9);
  EXPECT_NEAR(scalar(metric(0, 0)), 3.9754180442678586, 1e-10);
  EXPECT_NEAR(scalar(metric(1, 1)), 3.9754180442678586, 1e-10);
  EXPECT_NEAR(scalar(force(0)), -0.00020885399148907379, 1e-12);
  EXPECT_NEAR(scalar(force(1)), 0.00003797345299801343, 1e-12);
  EXPECT_NEAR(scalar(force(2)), 0.000037973452998013406, 1e-12);
}

TEST(FabricLeaves, CollisionTermsCoverClearBoundaryApproachRecedeAndStop) {
  const casadi::SX x = casadi::SX::sym("x");
  const casadi::SX xdot = casadi::SX::sym("xdot");
  const LeafTerms terms = makeCollisionTerms(x, xdot, 0.5);
  const std::vector<casadi::SX> inputs{x, xdot};

  struct GoldenCase {
    double distance;
    double speed;
    double geometry;
    double metric;
    double force;
  };
  const std::vector<GoldenCase> cases{
      {10.0, -0.1, -5e-8, 0.01, -1e-5},
      {1.0, -0.1, -0.005, 1.0, -0.01},
      {0.12, -0.18, -651.0416666666666, 69.44444444444444, -18.749999999999993},
      {0.12, 0.18, 0.0, 69.44444444444444, -18.749999999999993},
      {0.12, 0.0, 0.0, 69.44444444444444, 0.0},
  };
  for (const auto &golden : cases) {
    const std::vector<casadi::DM> values{{golden.distance}, {golden.speed}};
    EXPECT_NEAR(scalar(evaluate_leaf(terms.geometry, inputs, values)), golden.geometry, 1e-9);
    EXPECT_NEAR(scalar(evaluate_leaf(terms.metric, inputs, values)), golden.metric, 1e-9);
    EXPECT_NEAR(scalar(evaluate_leaf(terms.force, inputs, values)), golden.force, 1e-9);
  }

  const std::vector<casadi::DM> moving_values{{0.07}, {-0.31}};
  EXPECT_NEAR(scalar(evaluate_leaf(terms.geometry, inputs, moving_values)), -28589.278276908422,
              1e-8);
  EXPECT_NEAR(scalar(evaluate_leaf(terms.metric, inputs, moving_values)), 204.0816326530612, 1e-9);
  EXPECT_NEAR(scalar(evaluate_leaf(terms.force, inputs, moving_values)), -280.1749271137025, 1e-9);
}

TEST(FabricLeaves, PlaneAndJointLimitTermsMatchFrozenGoldenTerms) {
  const casadi::SX x = casadi::SX::sym("x");
  const casadi::SX xdot = casadi::SX::sym("xdot");
  const LeafTerms plane = makePlaneTerms(x, xdot);
  const LeafTerms limit = makeJointLimitTerms(x, xdot);

  EXPECT_NEAR(scalar(evaluate_leaf(plane.geometry, {x, xdot}, {{0.09}, {-0.1}})),
              -846.7543904215146, 1e-9);
  EXPECT_NEAR(scalar(evaluate_leaf(plane.metric, {x, xdot}, {{0.09}, {-0.1}})), 2.2222222222222223,
              1e-12);
  EXPECT_NEAR(scalar(evaluate_leaf(plane.force, {x, xdot}, {{0.09}, {-0.1}})), -0.1234567901234568,
              1e-12);
  EXPECT_NEAR(scalar(evaluate_leaf(limit.geometry, {x, xdot}, {{0.05}, {-0.2}})), -0.08, 1e-12);
  EXPECT_NEAR(scalar(evaluate_leaf(limit.metric, {x, xdot}, {{0.05}, {-0.2}})), 4.0, 1e-12);
  EXPECT_NEAR(scalar(evaluate_leaf(limit.force, {x, xdot}, {{0.05}, {-0.2}})), -1.6, 1e-12);
}

TEST(FabricLeaves, DynamicObstaclePullbackUsesMotionAccelerationAndEveryLink) {
  const PandaKinematics kinematics;
  const casadi::SX q = casadi::SX::sym("q", 7);
  const casadi::SX qdot = casadi::SX::sym("qdot", 7);
  const casadi::SX center = casadi::SX::sym("center", 3);
  const casadi::SX velocity = casadi::SX::sym("velocity", 3);
  const casadi::SX acceleration = casadi::SX::sym("acceleration", 3);
  const casadi::SX obstacle_radius = casadi::SX::sym("obstacle_radius");
  const casadi::SX body_radius = casadi::SX::sym("body_radius");
  const std::vector<casadi::SX> inputs{
      q, qdot, center, velocity, acceleration, obstacle_radius, body_radius};
  const std::vector<casadi::DM> values{{0.0, -0.78, 0.0, -2.35, 0.0, 1.57, 0.78},
                                       {0.02, -0.01, 0.03, -0.02, 0.01, 0.0, -0.01},
                                       {0.45, 0.0, 0.45},
                                       {0.0, 0.12, 0.0},
                                       {0.0, -0.03, 0.0},
                                       {0.08},
                                       {0.09}};

  for (const std::string_view frame : PandaKinematics::supported_frames()) {
    if (frame == "panda_grasp") continue;
    const casadi::SX transform = kinematics.transform(q, frame);
    const casadi::SX position = transform(casadi::Slice(0, 3), 3);
    const FabricLeaf leaf = makeDynamicSphereLeaf(q, qdot, position, center, velocity, acceleration,
                                                  obstacle_radius, body_radius, LeafParameters{});
    const casadi::DM metric = evaluate_leaf(leaf.contribution.metric, inputs, values);
    const casadi::DM force = evaluate_leaf(leaf.contribution.force, inputs, values);
    EXPECT_EQ(metric.size1(), 7) << frame;
    EXPECT_EQ(metric.size2(), 7) << frame;
    EXPECT_EQ(force.size1(), 7) << frame;
    EXPECT_TRUE(all_finite(metric)) << frame;
    EXPECT_TRUE(all_finite(force)) << frame;
  }
}

TEST(FabricLeaves, HighLevelBuildersExposeMappedTaskCoordinates) {
  const casadi::SX q = casadi::SX::sym("builder_q", 3);
  const casadi::SX qdot = casadi::SX::sym("builder_qdot", 3);
  const casadi::SX reference = casadi::SX::sym("builder_reference", 3);
  const casadi::SX reference_velocity = casadi::SX::sym("builder_reference_velocity", 3);
  const casadi::SX reference_acceleration = casadi::SX::sym("builder_reference_acceleration", 3);
  const FabricLeaf attractor =
      makeDynamicAttractorLeaf(q, qdot, q, reference, reference_velocity, reference_acceleration,
                               casadi::SX(1.0), LeafParameters{});
  const FabricLeaf sphere =
      makeDynamicSphereLeaf(q, qdot, q, reference, reference_velocity, reference_acceleration,
                            casadi::SX(0.1), casadi::SX(0.1), LeafParameters{});
  const casadi::SX plane =
      casadi::SX::vertcat({casadi::SX(0.0), casadi::SX(0.0), casadi::SX(1.0), casadi::SX(0.0)});
  const FabricLeaf table = makePlaneLeaf(q, qdot, q, plane, casadi::SX(0.01));
  const std::vector<casadi::SX> inputs{q, qdot, reference, reference_velocity,
                                       reference_acceleration};
  const std::vector<casadi::DM> values{
      {0.224, 0.0, 0.0}, {-0.036, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, -0.03, 0.0}};

  const casadi::DM attractor_position = evaluate_leaf(attractor.task_position, inputs, values);
  const casadi::DM sphere_position = evaluate_leaf(sphere.task_position, inputs, values);
  const casadi::DM sphere_velocity = evaluate_leaf(sphere.task_velocity, inputs, values);
  const casadi::DM table_position =
      evaluate_leaf(table.task_position, {q, qdot}, {{0.0, 0.0, 0.10}, {0.0, 0.0, -0.1}});
  EXPECT_NEAR(scalar(attractor_position(0)), 0.224, 1e-12);
  EXPECT_NEAR(scalar(sphere_position), 0.12, 1e-12);
  EXPECT_NEAR(scalar(sphere_velocity), -0.18, 1e-12);
  EXPECT_NEAR(scalar(table_position), 0.09, 1e-12);

  const casadi::SX limit_q = casadi::SX::sym("limit_q", 2);
  const casadi::SX limit_qdot = casadi::SX::sym("limit_qdot", 2);
  const FabricLeaf lower = makeJointLimitLeaf(limit_q, limit_qdot, 0, 0.0, JointLimitSide::kLower);
  const FabricLeaf upper = makeJointLimitLeaf(limit_q, limit_qdot, 0, 0.1, JointLimitSide::kUpper);
  EXPECT_NEAR(
      scalar(evaluate_leaf(lower.task_velocity, {limit_q, limit_qdot}, {{0.05, 0.0}, {-0.2, 0.0}})),
      -0.2, 1e-12);
  EXPECT_NEAR(
      scalar(evaluate_leaf(upper.task_velocity, {limit_q, limit_qdot}, {{0.05, 0.0}, {0.2, 0.0}})),
      -0.2, 1e-12);
}

TEST(FabricLeaves, RejectsInvalidLeafParametersAndJointIndex) {
  LeafParameters invalid;
  invalid.collision_finsler_gain = 0.0;
  const casadi::SX x = casadi::SX::sym("invalid_x");
  const casadi::SX xdot = casadi::SX::sym("invalid_xdot");
  EXPECT_THROW(makeAttractorTerms(x, xdot, casadi::SX(1.0), invalid), FabricConfigurationError);
  EXPECT_THROW(
      makeJointLimitLeaf(casadi::SX::sym("q_invalid", 2), casadi::SX::sym("qdot_invalid", 2), 2,
                         0.0, JointLimitSide::kLower),
      FabricConfigurationError);
}

TEST(FabricLeaves, DamperUsesConfiguredGoalEpsilonAndGain) {
  const casadi::SX x = casadi::SX::sym("x", 3);
  const casadi::SX acceleration_execution = casadi::SX::sym("a_ex");
  const casadi::SX acceleration_leaf = casadi::SX::sym("a_le");
  const casadi::SX beta =
      damperBeta(x, acceleration_execution, acceleration_leaf, LeafParameters{});
  const double value = scalar(evaluate_leaf(beta, {x, acceleration_execution, acceleration_leaf},
                                            {{0.02, 0.0, 0.0}, {0.4}, {-0.1}}));
  EXPECT_NEAR(value, 3.76, 1e-12);
}

}  // namespace
}  // namespace motion
