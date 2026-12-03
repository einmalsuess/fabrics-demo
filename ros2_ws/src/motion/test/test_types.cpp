#include <gtest/gtest.h>

#include <limits>
#include <type_traits>

#include "motion/errors.hpp"
#include "motion/types.hpp"

namespace motion {
namespace {

static_assert(JointVector::RowsAtCompileTime == 7);
static_assert(JointLimits::RowsAtCompileTime == 7);
static_assert(JointLimits::ColsAtCompileTime == 2);
static_assert(std::is_base_of_v<std::runtime_error, FabricConfigurationError>);
static_assert(std::is_base_of_v<std::runtime_error, FabricEvaluationError>);

TEST(PlannerTypes, AcceptFiniteSevenJointConfiguration) {
  PlannerConfig config;
  config.time_step = 0.005;
  config.body_radius = 0.09;
  config.hand_radius = 0.08;
  config.payload_hand_radius = 0.12;
  config.minimum_clearance = 0.03;
  config.dynamic_obstacle_buffer = 0.025;
  config.table_hand_radius = 0.06;
  config.velocity_limits = JointVector::Constant(1.8);
  config.joint_limits.col(0) = JointVector::Constant(-2.0);
  config.joint_limits.col(1) = JointVector::Constant(2.0);
  config.collision_links = {"panda_link3", "panda_link9"};

  EXPECT_NO_THROW(config.validate());

  PlannerInput input;
  input.q.setZero();
  input.qdot.setZero();
  input.reference.position << 0.45, 0.0, 0.35;
  input.reference.velocity.setZero();
  input.reference.acceleration.setZero();
  EXPECT_TRUE(input.finite());

  PlannerOutput output;
  output.velocity.setZero();
  EXPECT_TRUE(output.finite());
}

TEST(PlannerTypes, RejectInvalidConfigurationAndInput) {
  PlannerConfig config;
  config.time_step = 0.0;
  EXPECT_THROW(config.validate(), FabricConfigurationError);

  config.time_step = 0.005;
  config.body_radius = 0.09;
  config.hand_radius = 0.08;
  config.payload_hand_radius = 0.12;
  config.minimum_clearance = 0.03;
  config.dynamic_obstacle_buffer = 0.025;
  config.table_hand_radius = 0.06;
  config.velocity_limits = JointVector::Ones();
  config.joint_limits.col(0) = JointVector::Constant(-2.0);
  config.joint_limits.col(1) = JointVector::Constant(2.0);
  config.collision_links = {"panda_link3", "panda_link3"};
  EXPECT_THROW(config.validate(), FabricConfigurationError);

  PlannerInput input;
  input.q.setZero();
  input.qdot.setZero();
  input.q(3) = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(input.finite());
}

}  // namespace
}  // namespace motion
