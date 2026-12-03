#include <gtest/gtest.h>

#include "core/config.hpp"

namespace core {

TEST(CoreConfig, LoadsCompleteAvoidanceDemoContract) {
  const AppConfig config = load_config(PHASE3_CONFIG_PATH);
  EXPECT_EQ(config.scenario.name, "avoidance_demo");
  EXPECT_DOUBLE_EQ(config.simulation.planner_dt, 0.005);
  EXPECT_EQ(config.robot.initial_q.size(), 7);
  EXPECT_EQ(config.robot.joint_soft_limits.rows(), 7);
  EXPECT_EQ(config.dynamic_obstacles.max_count, 6);
  EXPECT_DOUBLE_EQ(config.dynamic_obstacles.trajectory.axis.norm(), 1.0);
  EXPECT_DOUBLE_EQ(config.pick.descent_rate, 0.20);
  EXPECT_DOUBLE_EQ(config.place.settling_duration, 0.20);
  EXPECT_EQ(config.fabrics.collision_links.size(), 6);
  EXPECT_EQ(config.grasp.release_dwell_steps, 80);
  EXPECT_DOUBLE_EQ(config.safety.planner_timeout, 0.005);
  EXPECT_EQ(config.fsm.max_grasp_retries, 2);
  EXPECT_DOUBLE_EQ(config.evaluation.maximum_planning_p99_ms, 5.0);
}

TEST(CoreConfig, RejectsUnknownAndIncompleteConfiguration) {
  EXPECT_THROW(load_config(PHASE3_BAD_CONFIG_PATH), ConfigError);
}

}  // namespace core
