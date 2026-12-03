#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <optional>
#include <string>
#include <vector>

#include "motion/types.hpp"

namespace core {

enum class PickPlacePhase {
  kReset,
  kWaitReachable,
  kTrackPregrasp,
  kMatchVelocity,
  kDescend,
  kCloseGripper,
  kVerifyGrasp,
  kLift,
  kTransfer,
  kLower,
  kRelease,
  kRetreat,
  kSuccess,
  kAbort
};
[[nodiscard]] std::string to_string(PickPlacePhase phase);
[[nodiscard]] PickPlacePhase phase_from_string(const std::string &value);

struct RobotState {
  motion::JointVector q{motion::JointVector::Zero()},
      qdot{motion::JointVector::Zero()};
};
struct RigidBodyState {
  double measurement_time{};
  Eigen::Vector3d position{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond orientation{Eigen::Quaterniond::Identity()};
  Eigen::Vector3d linear_velocity{Eigen::Vector3d::Zero()};
  Eigen::Vector3d angular_velocity{Eigen::Vector3d::Zero()};
  Eigen::Vector3d linear_acceleration{Eigen::Vector3d::Zero()};
  Eigen::Matrix3d position_covariance{Eigen::Matrix3d::Zero()};
  bool valid{true};
};
struct ContactState {
  bool left_finger_object{}, right_finger_object{}, forbidden_contact{};
  double minimum_clearance{1.0};
  bool object_supported{};
  double relative_speed{};
  double minimum_table_clearance{1.0};
};
struct WorldSnapshot {
  double time{};
  RobotState robot;
  RigidBodyState object;
  std::vector<RigidBodyState> obstacles;
  ContactState contacts;
  double gripper_width{};
  std::optional<Eigen::Vector3d> end_effector_position;
  bool grasp_constraint_active{};
  void validate() const;
};
struct TaskDirective {
  PickPlacePhase phase{PickPlacePhase::kReset};
  double gripper_target{};
  bool use_dynamic_object_goal{}, use_place_goal{}, payload_attached{}, grasp_constraint_active{};
};
struct GraspDecision {
  bool constraint_active{}, object_drive_enabled{true};
  std::optional<Eigen::Matrix4d> hand_to_object;
};

}  // namespace core
