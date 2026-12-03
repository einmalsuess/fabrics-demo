#include <gtest/gtest.h>

#include "core/command_adapter.hpp"

namespace core {

TEST(CommandAdapter, BuildsBoundedFiveMillisecondPositionTarget) {
  const AppConfig config = load_config(PHASE3_CONFIG_PATH);
  const auto target = build_short_trajectory_target(
      config.robot.initial_q, motion::JointVector::Constant(100.0),
      config.simulation.planner_dt, config.robot.velocity_limits, config.robot.joint_soft_limits);
  EXPECT_EQ(target.joint_names.front(), "panda_joint1");
  EXPECT_EQ(target.joint_names.back(), "panda_joint7");
  EXPECT_EQ(target.time_from_start, std::chrono::milliseconds(5));
  EXPECT_TRUE(((target.positions - config.robot.initial_q).array().abs() <= 0.01 + 1e-12).all());
}

TEST(CommandAdapter, BoundsIntegratedTargetToMeasuredTrackingWindow) {
  const AppConfig config = load_config(PHASE3_CONFIG_PATH);
  const auto target = integrate_arm_target(
      motion::JointVector::Constant(1.0), config.robot.initial_q,
      motion::JointVector::Constant(2.0), 0.005, config.robot.joint_soft_limits);
  EXPECT_TRUE(((target - config.robot.initial_q).array().abs() <= 0.05 + 1e-12).all());
}

}  // namespace core
