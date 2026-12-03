#include "core/safety.hpp"

#include <cmath>

namespace core {

void SafetySupervisor::reset() {
  previous_.setZero();
  saturation_count_ = 0;
}

SafetyResult SafetySupervisor::filter(const WorldSnapshot &snapshot,
                                      const motion::JointVector &proposed,
                                      bool enforce_obstacle_clearance) {
  const auto abort = [](const std::string &reason) {
    return SafetyResult{motion::JointVector::Zero(), true, reason};
  };
  if (!proposed.array().isFinite().all()) return abort("PLANNER_NONFINITE");
  if (snapshot.contacts.forbidden_contact) return abort("COLLISION");
  if (enforce_obstacle_clearance &&
      snapshot.contacts.minimum_clearance <
          config_.safety.minimum_clearance + config_.safety.clearance_stop_margin)
    return abort("CLEARANCE_GUARD");
  if (snapshot.contacts.minimum_table_clearance < config_.safety.table_clearance_stop)
    return abort("TABLE_CLEARANCE_GUARD");
  if ((snapshot.robot.q.array() < config_.robot.joint_soft_limits.col(0).array() - 0.05).any() ||
      (snapshot.robot.q.array() > config_.robot.joint_soft_limits.col(1).array() + 0.05).any())
    return abort("JOINT_LIMIT");
  motion::JointVector command =
      proposed.cwiseMax(-config_.robot.velocity_limits).cwiseMin(config_.robot.velocity_limits);
  const auto maximum_delta = config_.robot.acceleration_limits * config_.simulation.planner_dt;
  command = command.cwiseMax(previous_ - maximum_delta).cwiseMin(previous_ + maximum_delta);
  const auto predicted = snapshot.robot.q + config_.simulation.planner_dt * command;
  for (int joint = 0; joint < 7; ++joint) {
    if ((predicted(joint) >= config_.robot.joint_soft_limits(joint, 1) && command(joint) > 0.0) ||
        (predicted(joint) <= config_.robot.joint_soft_limits(joint, 0) && command(joint) < 0.0))
      command(joint) = 0.0;
  }
  const bool saturated = !command.isApprox(proposed, 1e-8);
  saturation_count_ = saturated ? saturation_count_ + 1 : 0;
  previous_ = command;
  return {command, false, {}};
}

}  // namespace core
