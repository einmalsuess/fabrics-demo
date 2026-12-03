#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>

#include "bringup/evaluation_accumulator.hpp"

using namespace bringup;

namespace {
interfaces::msg::TrackedRigidBody body(const std::string &id, double stamp,
                                                          double x) {
  interfaces::msg::TrackedRigidBody result;
  result.object_id = id;
  result.header.stamp.sec = static_cast<std::int32_t>(stamp);
  result.header.stamp.nanosec = static_cast<std::uint32_t>((stamp - result.header.stamp.sec) * 1e9);
  result.source_stamp = result.header.stamp;
  result.pose.position.x = x;
  result.pose.orientation.w = 1.;
  result.valid = true;
  return result;
}

trajectory_msgs::msg::JointTrajectory command(double value) {
  trajectory_msgs::msg::JointTrajectory result;
  trajectory_msgs::msg::JointTrajectoryPoint point;
  point.positions.assign(7, value);
  result.points.push_back(point);
  return result;
}
}  // namespace

TEST(Evaluator, AssociatesBySourceStampAndAccumulatesRmse) {
  EvaluationAccumulator evaluator(.01, .05);
  interfaces::msg::TrackedRigidBodyArray truth;
  truth.bodies = {body("target_object", 1., .5), body("target_object", 1.04, .54)};
  evaluator.add_truth(truth);
  interfaces::msg::TrackedRigidBodyArray estimate;
  estimate.header.stamp.sec = 1;
  estimate.header.stamp.nanosec = 40000000;
  auto target = body("target_object", 1.004, .506);
  target.source_stamp.sec = 1;
  target.source_stamp.nanosec = 4000000;
  estimate.bodies = {target};
  evaluator.add_estimates(estimate);
  evaluator.add_estimates(estimate);
  interfaces::msg::TrackedRigidBodyArray missing;
  missing.bodies = {body("unknown", 2., 0.)};
  evaluator.add_estimates(missing);
  const auto summary = evaluator.summary();
  EXPECT_EQ(summary.matched_samples, 1U);
  EXPECT_EQ(summary.unmatched_samples, 1U);
  ASSERT_TRUE(summary.object_position_rmse);
  EXPECT_NEAR(*summary.object_position_rmse, .006, 1e-12);
  ASSERT_TRUE(summary.perception_latency_p95);
  EXPECT_NEAR(*summary.perception_latency_p95, .036, 1e-12);
}

TEST(Evaluator, CountsEdgesPhasesDigestAndControllerReferences) {
  EvaluationAccumulator evaluator;
  for (bool active : {false, true, true, false, true}) evaluator.add_collision(active);
  evaluator.add_phase("WAIT_REACHABLE");
  evaluator.add_phase("WAIT_REACHABLE");
  evaluator.add_phase("TRACK_PREGRASP");
  evaluator.add_safety("ACTIVE");
  evaluator.add_safety("ACTIVE");
  evaluator.add_safety("HOLD:STALE_OBJECT");
  geometry_msgs::msg::WrenchStamped wrench;
  wrench.wrench.force.x = 12.;
  wrench.wrench.force.y = 5.;
  evaluator.add_wrench(wrench);
  evaluator.add_command(command(.1));
  evaluator.add_command(command(.2));
  control_msgs::msg::JointTrajectoryControllerState state;
  state.reference.positions.assign(7, -.5);
  evaluator.add_controller_state(state);
  state.reference.positions.assign(7, .11);
  evaluator.add_controller_state(state);
  state.reference.positions.assign(7, .18);
  evaluator.add_controller_state(state);
  evaluator.add_clearance(.042);
  evaluator.add_clearance(.035);
  const auto summary = evaluator.summary();
  EXPECT_EQ(summary.forbidden_collision_count, 2U);
  EXPECT_EQ(summary.phase_sequence, (std::vector<std::string>{"WAIT_REACHABLE", "TRACK_PREGRASP"}));
  EXPECT_EQ(summary.safety_status_sequence,
            (std::vector<std::string>{"ACTIVE", "HOLD:STALE_OBJECT"}));
  EXPECT_NEAR(summary.maximum_wrench_newtons, 13., 1e-12);
  EXPECT_EQ(summary.matched_arm_commands, 2U);
  EXPECT_EQ(summary.unmatched_arm_commands, 0U);
  ASSERT_TRUE(summary.maximum_command_reference_error);
  EXPECT_NEAR(*summary.maximum_command_reference_error, .02, 1e-12);
  EXPECT_NE(summary.final_command_hash, std::string(64, '0'));
  const auto json = evaluator.summary_json();
  EXPECT_NE(json.find("\"matched_samples\""), std::string::npos);
  EXPECT_NE(json.find("\"final_command_hash\""), std::string::npos);
}

TEST(Evaluator, ReportsMissingTopicDiagnostics) {
  EvaluationAccumulator evaluator;
  const auto missing = evaluator.missing_topics();
  EXPECT_NE(std::find(missing.begin(), missing.end(), "/sim/ground_truth/bodies"), missing.end());
  EXPECT_NE(std::find(missing.begin(), missing.end(), "/tracked_bodies"), missing.end());
  const auto json = evaluator.summary_json();
  EXPECT_NE(json.find("\"missing_topics\":["), std::string::npos);
  EXPECT_NE(json.find("\"/tracked_bodies\""), std::string::npos);
}
