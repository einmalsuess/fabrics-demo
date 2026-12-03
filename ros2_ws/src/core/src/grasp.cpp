#include "core/grasp.hpp"

#include <cmath>

namespace core {

void GraspManager::reset() {
  contact_dwell_ = 0;
  release_dwell_ = 0;
  active_ = false;
  ever_grasped_ = false;
  hand_to_object_.reset();
}

Eigen::Matrix4d GraspManager::relative_transform(const WorldSnapshot &snapshot) const {
  Eigen::Matrix4d hand = kinematics_.transform(snapshot.robot.q, "panda_grasp");
  Eigen::Matrix4d grasp_to_hand = Eigen::Matrix4d::Identity();
  grasp_to_hand(2, 3) = -0.105;
  hand *= grasp_to_hand;
  Eigen::Matrix4d object = Eigen::Matrix4d::Identity();
  object.block<3, 3>(0, 0) = snapshot.object.orientation.normalized().toRotationMatrix();
  object.block<3, 1>(0, 3) = snapshot.object.position;
  return hand.inverse() * object;
}

GraspDecision GraspManager::update(const WorldSnapshot &snapshot, const TaskDirective &directive) {
  if (directive.phase == PickPlacePhase::kAbort) active_ = false;
  if (!active_ && directive.phase == PickPlacePhase::kVerifyGrasp) {
    const auto tool = kinematics_.transform(snapshot.robot.q, "panda_grasp");
    const bool qualified =
        snapshot.contacts.left_finger_object && snapshot.contacts.right_finger_object &&
        snapshot.contacts.relative_speed <= config_.grasp.maximum_relative_speed &&
        snapshot.end_effector_position &&
        (snapshot.end_effector_position->head<2>() - snapshot.object.position.head<2>()).norm() <=
            config_.grasp.maximum_center_offset &&
        -tool(2, 2) >= std::cos(config_.grasp.maximum_tool_tilt_degrees * M_PI / 180.0);
    contact_dwell_ = qualified ? contact_dwell_ + 1 : 0;
    if (contact_dwell_ >= config_.grasp.contact_dwell_steps) {
      active_ = config_.grasp.weld_enabled;
      ever_grasped_ = true;
      hand_to_object_ = relative_transform(snapshot);
    }
  } else if (!active_)
    contact_dwell_ = 0;
  if (active_ && directive.phase == PickPlacePhase::kRelease) {
    release_dwell_ = snapshot.contacts.object_supported &&
                             snapshot.gripper_width >= config_.grasp.open_width - 0.01
                         ? release_dwell_ + 1
                         : 0;
    if (release_dwell_ >= config_.grasp.release_dwell_steps) active_ = false;
  } else
    release_dwell_ = 0;
  return {active_, !ever_grasped_, hand_to_object_};
}

}  // namespace core
