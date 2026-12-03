#include <gtest/gtest.h>

#include <boost/property_tree/json_parser.hpp>
#include <boost/property_tree/ptree.hpp>

#include "core/fsm.hpp"

namespace core {
TEST(PickPlaceFsm, DescentRequiresElapsedSimulationTime) {
  const auto config = load_config(PHASE3_CONFIG_PATH);
  PickPlaceFsm fsm(config);
  fsm.restore_phase(PickPlacePhase::kMatchVelocity, 1.0);
  WorldSnapshot state;
  state.robot.q = config.robot.initial_q;
  state.time = 1.0;
  state.object.position = Eigen::Vector3d(0.45, -0.1, 0.02);
  state.end_effector_position =
      state.object.position + Eigen::Vector3d(0, 0, config.pick.pregrasp_height);
  state.contacts.relative_speed = 0.01;
  for (int i = 0; i < 20; ++i) EXPECT_EQ(fsm.update(state).phase, PickPlacePhase::kMatchVelocity);
  state.time = 1.019;
  EXPECT_EQ(fsm.update(state).phase, PickPlacePhase::kMatchVelocity);
  state.time = 1.020;
  EXPECT_EQ(fsm.update(state).phase, PickPlacePhase::kDescend);

  fsm.restore_phase(PickPlacePhase::kMatchVelocity, 2.0);
  state.time = 2.0;
  static_cast<void>(fsm.update(state));
  state.time = 2.019;
  static_cast<void>(fsm.update(state));
  fsm.interrupt_dwell();
  state.time = 2.1;
  EXPECT_EQ(fsm.update(state).phase, PickPlacePhase::kMatchVelocity);
  state.time = 2.12;
  EXPECT_EQ(fsm.update(state).phase, PickPlacePhase::kDescend);
}

namespace {
WorldSnapshot snapshot(const AppConfig &config) {
  WorldSnapshot value;
  value.robot.q = config.robot.initial_q;
  value.object.position << 0.45, -0.1, 0.02;
  value.end_effector_position = Eigen::Vector3d(0.4, 0.0, 0.3);
  value.gripper_width = 0.08;
  return value;
}
}  // namespace

TEST(PickPlaceFsm, MatchesFrozenApproachAndGraspTransitions) {
  const AppConfig config = load_config(PHASE3_CONFIG_PATH);
  PickPlaceFsm fsm(config);
  auto state = snapshot(config);
  fsm.restore_phase(PickPlacePhase::kWaitReachable, 0.0);
  TaskDirective directive;
  for (int i = 0; i <= 4; ++i) {
    state.time = i * 0.005;
    directive = fsm.update(state);
  }
  EXPECT_EQ(directive.phase, PickPlacePhase::kTrackPregrasp);
  EXPECT_TRUE(directive.use_dynamic_object_goal);

  fsm.restore_phase(PickPlacePhase::kVerifyGrasp, 0.0);
  state.grasp_constraint_active = true;
  for (int i = 0; i <= 4; ++i) {
    state.time = 0.02 + i * 0.005;
    directive = fsm.update(state);
  }
  EXPECT_EQ(directive.phase, PickPlacePhase::kLift);
  EXPECT_TRUE(directive.payload_attached);
}

TEST(PickPlaceFsm, LatchesCollisionAndRetriesGraspTimeout) {
  const AppConfig config = load_config(PHASE3_CONFIG_PATH);
  PickPlaceFsm fsm(config);
  auto state = snapshot(config);
  state.contacts.forbidden_contact = true;
  EXPECT_EQ(fsm.update(state).phase, PickPlacePhase::kAbort);
  EXPECT_EQ(fsm.failure_reason(), "COLLISION");
  state.contacts.forbidden_contact = false;
  EXPECT_EQ(fsm.update(state).phase, PickPlacePhase::kAbort);
}

TEST(PickPlaceFsm, MatchesAllFrozenStateMachineCases) {
  boost::property_tree::ptree oracle;
  boost::property_tree::read_json(FSM_REFERENCE_PATH, oracle);
  const AppConfig config = load_config(PHASE3_CONFIG_PATH);
  for (const auto &case_node : oracle.get_child("state_machine_cases")) {
    const auto &record = case_node.second;
    PickPlaceFsm fsm(config);
    fsm.restore_phase(phase_from_string(record.get<std::string>("initial_phase")), 0.0);
    WorldSnapshot state;
    state.robot.q = config.robot.initial_q;
    int index = 0;
    for (const auto &item : record.get_child("object_position"))
      state.object.position(index++) = item.second.get_value<double>();
    index = 0;
    Eigen::Vector3d end_effector;
    for (const auto &item : record.get_child("end_effector_position"))
      end_effector(index++) = item.second.get_value<double>();
    state.end_effector_position = end_effector;
    state.time = record.get<double>("time", 0.0);
    state.gripper_width = record.get<double>("gripper_width");
    state.contacts.object_supported = record.get<bool>("object_supported");
    state.grasp_constraint_active = record.get<bool>("grasp_constraint_active");
    state.contacts.left_finger_object = state.grasp_constraint_active;
    state.contacts.right_finger_object = state.grasp_constraint_active;
    TaskDirective directive;
    const double initial_time = state.time;
    for (int update = 0; update <= record.get<int>("updates"); ++update) {
      state.time = initial_time + update * config.simulation.planner_dt;
      directive = fsm.update(state);
    }
    const auto &expected = record.get_child("result");
    EXPECT_EQ(to_string(directive.phase), expected.get<std::string>("phase"))
        << record.get<std::string>("name");
    EXPECT_EQ(directive.use_dynamic_object_goal, expected.get<bool>("use_dynamic_object_goal"));
    EXPECT_EQ(directive.use_place_goal, expected.get<bool>("use_place_goal"));
    EXPECT_EQ(directive.payload_attached, expected.get<bool>("payload_attached"));
    EXPECT_DOUBLE_EQ(directive.gripper_target, expected.get<double>("gripper_target"));
  }
}

}  // namespace core
