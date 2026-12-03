#include <gtest/gtest.h>

#include <limits>

#include "core/safety.hpp"

namespace core {
namespace {
WorldSnapshot snapshot(const AppConfig &config) {
  WorldSnapshot value;
  value.robot.q = config.robot.initial_q;
  value.contacts.minimum_clearance = 1.0;
  value.contacts.minimum_table_clearance = 1.0;
  return value;
}
}  // namespace

TEST(SafetySupervisor, AppliesVelocityAccelerationAndPredictiveLimits) {
  const AppConfig config = load_config(PHASE3_CONFIG_PATH);
  SafetySupervisor supervisor(config);
  auto state = snapshot(config);
  const auto bounded = supervisor.filter(state, motion::JointVector::Constant(100.0));
  EXPECT_FALSE(bounded.abort);
  EXPECT_TRUE((bounded.qdot_command.array().abs() <= 0.05 + 1e-12).all());
  state.robot.q = config.robot.joint_soft_limits.col(1).array() - 1e-5;
  const auto limits = supervisor.filter(state, motion::JointVector::Ones());
  EXPECT_TRUE((limits.qdot_command.array() <= 0.0).all());
}

TEST(SafetySupervisor, RejectsNonfiniteCollisionAndClearance) {
  const AppConfig config = load_config(PHASE3_CONFIG_PATH);
  auto state = snapshot(config);
  SafetySupervisor supervisor(config);
  motion::JointVector proposed = motion::JointVector::Zero();
  proposed(0) = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(supervisor.filter(state, proposed).reason, "PLANNER_NONFINITE");
  state.contacts.minimum_clearance = 0.035;
  EXPECT_EQ(supervisor.filter(state, motion::JointVector::Zero()).reason,
            "CLEARANCE_GUARD");
}

}  // namespace core
