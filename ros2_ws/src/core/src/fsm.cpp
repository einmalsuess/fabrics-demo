#include "core/fsm.hpp"

#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>
#include <limits>
#include <set>

namespace core {

std::string to_string(PickPlacePhase phase) {
  static const char *names[] = {"RESET",    "WAIT_REACHABLE", "TRACK_PREGRASP", "MATCH_VELOCITY",
                                "DESCEND",  "CLOSE_GRIPPER",  "VERIFY_GRASP",   "LIFT",
                                "TRANSFER", "LOWER",          "RELEASE",        "RETREAT",
                                "SUCCESS",  "ABORT"};
  return names[static_cast<int>(phase)];
}

PickPlacePhase phase_from_string(const std::string &value) {
  for (int index = 0; index <= static_cast<int>(PickPlacePhase::kAbort); ++index) {
    const auto phase = static_cast<PickPlacePhase>(index);
    if (to_string(phase) == value) return phase;
  }
  throw StateError("unknown pick/place phase: " + value);
}

void WorldSnapshot::validate() const {
  if (!std::isfinite(time) || !robot.q.array().isFinite().all() ||
      !robot.qdot.array().isFinite().all() || !std::isfinite(gripper_width) ||
      gripper_width < 0.0 || !std::isfinite(object.measurement_time) ||
      !object.position.array().isFinite().all() ||
      !object.linear_velocity.array().isFinite().all() ||
      !object.linear_acceleration.array().isFinite().all() ||
      !object.position_covariance.array().isFinite().all() ||
      !object.position_covariance.isApprox(object.position_covariance.transpose(), 1e-12) ||
      Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d>(object.position_covariance)
              .eigenvalues()
              .minCoeff() < -1e-12 ||
      !std::isfinite(contacts.minimum_clearance) || !std::isfinite(contacts.relative_speed) ||
      contacts.relative_speed < 0.0 || !std::isfinite(contacts.minimum_table_clearance) ||
      (end_effector_position && !end_effector_position->array().isFinite().all()))
    throw StateError("world snapshot is invalid");
}

void PickPlaceFsm::reset() {
  interrupt_dwell();
  phase_ = PickPlacePhase::kReset;
  entry_time_ = 0.0;
  start_time_ = 0.0;
  last_time_ = -std::numeric_limits<double>::infinity();
  grasp_attempts_ = 0;
  failure_reason_.clear();
}
void PickPlaceFsm::restore_phase(PickPlacePhase phase, double entry_time) {
  interrupt_dwell();
  phase_ = phase;
  entry_time_ = entry_time;
  start_time_ = std::min(start_time_, entry_time);
  last_time_ = -std::numeric_limits<double>::infinity();
  failure_reason_.clear();
}
void PickPlaceFsm::transition(PickPlacePhase phase, double time, std::string reason) {
  phase_ = phase;
  entry_time_ = time;
  interrupt_dwell();
  failure_reason_ = std::move(reason);
}

TaskDirective PickPlaceFsm::directive() const {
  const std::set<PickPlacePhase> closed{PickPlacePhase::kCloseGripper, PickPlacePhase::kVerifyGrasp,
                                        PickPlacePhase::kLift, PickPlacePhase::kTransfer,
                                        PickPlacePhase::kLower};
  const std::set<PickPlacePhase> payload{PickPlacePhase::kLift, PickPlacePhase::kTransfer,
                                         PickPlacePhase::kLower};
  const std::set<PickPlacePhase> place{PickPlacePhase::kTransfer, PickPlacePhase::kLower,
                                       PickPlacePhase::kRelease, PickPlacePhase::kRetreat};
  const std::set<PickPlacePhase> dynamic{
      PickPlacePhase::kWaitReachable, PickPlacePhase::kTrackPregrasp,
      PickPlacePhase::kMatchVelocity, PickPlacePhase::kDescend,
      PickPlacePhase::kCloseGripper,  PickPlacePhase::kVerifyGrasp,
      PickPlacePhase::kLift};
  return {phase_,
          closed.count(phase_) ? config_.grasp.closed_width : config_.grasp.open_width,
          dynamic.count(phase_) != 0,
          place.count(phase_) != 0,
          payload.count(phase_) != 0,
          payload.count(phase_) != 0};
}

std::pair<bool, PickPlacePhase> PickPlaceFsm::condition(const WorldSnapshot &s) const {
  const auto current = phase_;
  if (current == PickPlacePhase::kWaitReachable)
    return {
        (s.object.position + config_.pick.intercept_horizon * s.object.linear_velocity).norm() <=
            config_.pick.reach_radius,
        PickPlacePhase::kTrackPregrasp};
  if (current == PickPlacePhase::kTrackPregrasp && s.end_effector_position)
    return {(*s.end_effector_position - s.object.position -
             Eigen::Vector3d(0, 0, config_.pick.pregrasp_height))
                    .norm() <= config_.pick.position_tolerance,
            PickPlacePhase::kMatchVelocity};
  if (current == PickPlacePhase::kMatchVelocity)
    return {s.end_effector_position &&
                (*s.end_effector_position - s.object.position -
                 Eigen::Vector3d(0, 0, config_.pick.pregrasp_height))
                        .norm() <= config_.pick.position_tolerance &&
                s.contacts.relative_speed <= config_.pick.velocity_tolerance,
            PickPlacePhase::kDescend};
  if (current == PickPlacePhase::kDescend && s.end_effector_position)
    return {(*s.end_effector_position - s.object.position -
             Eigen::Vector3d(0, 0, config_.pick.grasp_height))
                    .norm() <= config_.pick.grasp_position_tolerance,
            PickPlacePhase::kCloseGripper};
  if (current == PickPlacePhase::kCloseGripper)
    return {s.gripper_width <= 0.015 ||
                (s.contacts.left_finger_object && s.contacts.right_finger_object &&
                 s.contacts.relative_speed <= config_.grasp.maximum_relative_speed),
            PickPlacePhase::kVerifyGrasp};
  if (current == PickPlacePhase::kVerifyGrasp)
    return {config_.grasp.weld_enabled
                ? s.grasp_constraint_active
                : (s.contacts.left_finger_object && s.contacts.right_finger_object &&
                   s.contacts.relative_speed <= config_.grasp.maximum_relative_speed),
            PickPlacePhase::kLift};
  if (current == PickPlacePhase::kLift)
    return {s.object.position.z() >= config_.place.position.z() + config_.object.size.z(),
            PickPlacePhase::kTransfer};
  if (current == PickPlacePhase::kTransfer)
    return {(s.object.position.head<2>() - config_.place.position.head<2>()).norm() <= 0.05,
            PickPlacePhase::kLower};
  if (current == PickPlacePhase::kLower)
    return {s.contacts.object_supported &&
                (s.object.position - config_.place.position).norm() <=
                    config_.place.release_position_tolerance &&
                s.object.linear_velocity.norm() <= config_.place.maximum_settling_speed,
            PickPlacePhase::kRelease};
  if (current == PickPlacePhase::kRelease)
    return {s.contacts.object_supported && !s.grasp_constraint_active &&
                s.gripper_width >= config_.grasp.open_width - 0.01,
            PickPlacePhase::kRetreat};
  if (current == PickPlacePhase::kRetreat && s.end_effector_position)
    return {s.end_effector_position->z() >= config_.place.position.z() + config_.object.size.z() &&
                (s.object.position - config_.place.position).norm() <=
                    config_.place.position_tolerance &&
                s.object.linear_velocity.norm() <= config_.place.maximum_settling_speed,
            PickPlacePhase::kSuccess};
  return {false, current};
}

TaskDirective PickPlaceFsm::update(const WorldSnapshot &s) {
  s.validate();
  if (s.time < last_time_) throw StateError("world snapshot timestamps must be monotonic");
  last_time_ = s.time;
  if (s.contacts.forbidden_contact) {
    transition(PickPlacePhase::kAbort, s.time, "COLLISION");
    return directive();
  }
  if (phase_ == PickPlacePhase::kReset) {
    start_time_ = s.time;
    transition(PickPlacePhase::kWaitReachable, s.time);
    return directive();
  }
  if (phase_ == PickPlacePhase::kSuccess || phase_ == PickPlacePhase::kAbort) return directive();
  if (s.time - start_time_ > config_.safety.global_timeout) {
    transition(PickPlacePhase::kAbort, s.time, "GLOBAL_TIMEOUT");
    return directive();
  }
  const std::set<PickPlacePhase> pregrasp{
      PickPlacePhase::kWaitReachable, PickPlacePhase::kTrackPregrasp,
      PickPlacePhase::kMatchVelocity, PickPlacePhase::kDescend,
      PickPlacePhase::kCloseGripper,  PickPlacePhase::kVerifyGrasp};
  if (!s.object.valid && pregrasp.count(phase_)) {
    transition(PickPlacePhase::kWaitReachable, s.time);
    return directive();
  }
  const double timeout = phase_ == PickPlacePhase::kVerifyGrasp ? config_.fsm.grasp_timeout
                                                                : config_.fsm.phase_timeout;
  if (s.time - entry_time_ > timeout) {
    const std::set<PickPlacePhase> retry{PickPlacePhase::kMatchVelocity, PickPlacePhase::kDescend,
                                         PickPlacePhase::kCloseGripper,
                                         PickPlacePhase::kVerifyGrasp};
    if (retry.count(phase_) && grasp_attempts_ < config_.fsm.max_grasp_retries) {
      ++grasp_attempts_;
      transition(PickPlacePhase::kTrackPregrasp, s.time);
      return directive();
    }
    const std::set<PickPlacePhase> place{PickPlacePhase::kLift, PickPlacePhase::kTransfer,
                                         PickPlacePhase::kLower, PickPlacePhase::kRelease,
                                         PickPlacePhase::kRetreat};
    std::string reason =
        place.count(phase_)
            ? "PLACE_TIMEOUT"
            : ((phase_ == PickPlacePhase::kCloseGripper || phase_ == PickPlacePhase::kVerifyGrasp)
                   ? "GRASP_FAILED"
                   : "PICK_TIMEOUT");
    transition(PickPlacePhase::kAbort, s.time, reason);
    return directive();
  }
  const auto [met, target] = condition(s);
  if (!met)
    interrupt_dwell();
  else if (!dwell_since_)
    dwell_since_ = s.time;
  double duration = config_.fsm.dwell_steps * config_.simulation.planner_dt;
  if (phase_ == PickPlacePhase::kLower)
    duration = std::max(duration, config_.place.settling_duration);
  if (met && s.time - *dwell_since_ + 1e-12 >= duration) transition(target, s.time);
  return directive();
}

}  // namespace core
