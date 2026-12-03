#include <gtest/gtest.h>

#include <controller_manager_msgs/msg/controller_state.hpp>
#include <controller_manager_msgs/msg/hardware_component_state.hpp>
#include <controller_manager_msgs/srv/list_controllers.hpp>
#include <controller_manager_msgs/srv/list_hardware_components.hpp>
#include <limits>

#include "bringup/planner_helpers.hpp"

using namespace bringup;

TEST(PlannerHelpers, BuildsPositionOnlyFiveMillisecondTrajectory) {
  motion::JointVector q = motion::JointVector::Zero();
  motion::JointVector qdot = motion::JointVector::Constant(99.);
  motion::JointVector speed = motion::JointVector::Constant(2.);
  motion::JointLimits limits;
  limits.col(0).setConstant(-1.);
  limits.col(1).setConstant(1.);
  const auto message = build_short_trajectory(q, qdot, .005, speed, limits, .02);
  ASSERT_EQ(message.points.size(), 1U);
  EXPECT_TRUE(message.points[0].velocities.empty());
  EXPECT_NEAR(message.points[0].positions[0], .01, 1e-12);
  EXPECT_EQ(message.points[0].time_from_start.nanosec, 5000000U);
}

TEST(PlannerHelpers, ExtractsOnlyValidObstaclesWithConfiguredRadius) {
  core::WorldSnapshot snapshot;
  core::RigidBodyState valid, invalid;
  valid.position = Eigen::Vector3d(1, 2, 3);
  valid.valid = true;
  invalid.valid = false;
  snapshot.obstacles = {valid, invalid};
  const auto obstacles = extract_obstacles(snapshot, .07);
  ASSERT_EQ(obstacles.size(), 1U);
  EXPECT_EQ(obstacles[0].id, "tracked_0");
  EXPECT_DOUBLE_EQ(obstacles[0].radius, .07);
}

TEST(PlannerHelpers, ClassifiesReadinessResetAndHoldSnapshot) {
  EXPECT_TRUE(
      control_plane_is_ready({{"arm_controller", "active"}, {"gripper_controller", "active"}},
                             {{"PandaSystem", "active"}}));
  EXPECT_FALSE(
      control_plane_is_ready({{"arm_controller", "inactive"}}, {{"PandaSystem", "active"}}));
  EXPECT_FALSE(safety_stop_requires_reset("CLEARANCE_GUARD"));
  EXPECT_TRUE(safety_stop_requires_reset("WRENCH_ABORT"));
  core::WorldSnapshot last;
  last.time = 7.;
  EXPECT_EQ(select_hold_snapshot(std::nullopt, last)->time, 7.);
}

TEST(PlannerHelpers, RejectsStaleControlPlaneState) {
  const std::vector<NamedState> controllers{{"arm_controller", "active"},
                                            {"gripper_controller", "active"}};
  const std::vector<NamedState> hardware{{"PandaSystem", "active"}};
  EXPECT_TRUE(control_plane_is_ready(controllers, hardware, 10.0, 9.6, 9.7, 0.5));
  EXPECT_FALSE(control_plane_is_ready(controllers, hardware, 10.0, 9.4, 9.7, 0.5));
  EXPECT_FALSE(control_plane_is_ready(controllers, hardware, 10.0, 9.6, 9.4, 0.5));
  EXPECT_FALSE(control_plane_is_ready(controllers, hardware, 10.0, std::nullopt, 9.7, 0.5));
  EXPECT_FALSE(control_plane_is_ready(controllers, hardware,
                                      std::numeric_limits<double>::quiet_NaN(), 9.6, 9.7, 0.5));
  EXPECT_TRUE(control_plane_is_ready({{"arm_controller", "active"}}, hardware, {"arm_controller"},
                                     {"PandaSystem"}, 10.0, 9.6, 9.7, 0.5));
}

TEST(PlannerHelpers, RejectsInvalidTrajectoryInputs) {
  motion::JointVector q = motion::JointVector::Zero();
  motion::JointVector speed = motion::JointVector::Ones();
  motion::JointLimits limits;
  limits.col(0).setConstant(-1.);
  limits.col(1).setConstant(1.);
  EXPECT_THROW(build_short_trajectory(q, q, 0., speed, limits), std::invalid_argument);
  speed(2) = 0.;
  EXPECT_THROW(build_short_trajectory(q, q, .005, speed, limits), std::invalid_argument);
}

TEST(PlannerHelpers, IntegrationUsesSimulationTimeAtBothPlaybackRates) {
  for (int callbacks_per_tick : {1, 10}) {
    std::optional<double> previous;
    double integrated = 0.;
    for (int tick = 0; tick <= 20; ++tick) {
      for (int repeat = 0; repeat < callbacks_per_tick; ++repeat) {
        const auto dt = elapsed_control_step(tick * .0005, .005, previous);
        if (dt) integrated += .1 * *dt;
      }
    }
    EXPECT_NEAR(integrated, .001, 1e-12);
  }
  std::optional<double> previous = 10.;
  EXPECT_FALSE(elapsed_control_step(10., .005, previous));
  EXPECT_FALSE(elapsed_control_step(0., .005, previous));
  EXPECT_NEAR(*elapsed_control_step(.006, .005, previous), .006, 1e-12);
  EXPECT_NEAR(*elapsed_control_step(.010, .005, previous), .004, 1e-12);
}

TEST(PlannerHelpers, CopiesControllerManagerResponsesIntoOwnedState) {
  controller_manager_msgs::srv::ListControllers::Response controllers;
  controller_manager_msgs::msg::ControllerState controller;
  controller.name = "arm_controller";
  controller.state = "active";
  controllers.controller.push_back(controller);
  controller_manager_msgs::srv::ListHardwareComponents::Response hardware;
  controller_manager_msgs::msg::HardwareComponentState component;
  component.name = "PandaSystem";
  component.state.label = "active";
  hardware.component.push_back(component);
  EXPECT_EQ(controller_states(controllers),
            (std::vector<NamedState>{{"arm_controller", "active"}}));
  EXPECT_EQ(hardware_states(hardware), (std::vector<NamedState>{{"PandaSystem", "active"}}));
}
