#include <gtest/gtest.h>

#include "core/grasp.hpp"

namespace core {
namespace {
TaskDirective directive(PickPlacePhase phase) {
  TaskDirective d;
  d.phase = phase;
  return d;
}
WorldSnapshot snapshot(const AppConfig &config) {
  WorldSnapshot value;
  value.robot.q = config.robot.initial_q;
  value.object.position << 0.306890, -0.0, 0.4869;
  value.end_effector_position = value.object.position;
  value.contacts.left_finger_object = true;
  value.contacts.right_finger_object = true;
  value.gripper_width = 0.01;
  return value;
}
}  // namespace

TEST(GraspManager, RequiresQualifiedDwellAndSupportedReleaseDwell) {
  const AppConfig config = load_config(PHASE3_CONFIG_PATH);
  GraspManager manager(config);
  auto state = snapshot(config);
  GraspDecision decision;
  for (int i = 0; i < 3; ++i) {
    decision = manager.update(state, directive(PickPlacePhase::kVerifyGrasp));
    EXPECT_FALSE(decision.constraint_active);
  }
  decision = manager.update(state, directive(PickPlacePhase::kVerifyGrasp));
  EXPECT_TRUE(decision.constraint_active);
  EXPECT_FALSE(decision.object_drive_enabled);
  EXPECT_TRUE(decision.hand_to_object.has_value());

  state.contacts.object_supported = true;
  state.gripper_width = 0.08;
  for (int i = 0; i < 80; ++i)
    decision = manager.update(state, directive(PickPlacePhase::kRelease));
  EXPECT_FALSE(decision.constraint_active);
}

}  // namespace core
