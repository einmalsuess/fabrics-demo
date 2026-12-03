#include "core/command_adapter.hpp"

#include <algorithm>
#include <cmath>

namespace core {
namespace {
void validate(const motion::JointVector &q,
              const motion::JointVector &qdot, double dt,
              const motion::JointLimits &limits, double margin) {
  if (!q.array().isFinite().all() || !qdot.array().isFinite().all() ||
      !limits.array().isFinite().all() || !std::isfinite(dt) || dt <= 0.0 ||
      !std::isfinite(margin) || margin < 0.0)
    throw StateError("command adapter inputs are invalid");
}
}  // namespace

motion::JointVector integrate_arm_target(
    const motion::JointVector &previous,
    const motion::JointVector &measured, const motion::JointVector &qdot,
    double dt, const motion::JointLimits &limits, double maximum_tracking_error,
    double control_margin) {
  validate(measured, qdot, dt, limits, control_margin);
  if (!previous.array().isFinite().all() || maximum_tracking_error < 0.0)
    throw StateError("invalid previous arm target");
  motion::JointVector target = previous + dt * qdot;
  for (int joint = 0; joint < 7; ++joint) {
    target(joint) = std::clamp(target(joint), measured(joint) - maximum_tracking_error,
                               measured(joint) + maximum_tracking_error);
    target(joint) = std::clamp(target(joint), limits(joint, 0) + control_margin,
                               limits(joint, 1) - control_margin);
  }
  return target;
}

TrajectoryTarget build_short_trajectory_target(
    const motion::JointVector &q, const motion::JointVector &qdot,
    double dt, const motion::JointVector &velocity_limits,
    const motion::JointLimits &limits, double control_margin) {
  validate(q, qdot, dt, limits, control_margin);
  if (!velocity_limits.array().isFinite().all() || (velocity_limits.array() <= 0.0).any())
    throw StateError("invalid velocity limits");
  const auto bounded = qdot.cwiseMax(-velocity_limits).cwiseMin(velocity_limits);
  TrajectoryTarget target;
  for (int joint = 1; joint <= 7; ++joint)
    target.joint_names.push_back("panda_joint" + std::to_string(joint));
  target.positions = q + dt * bounded;
  for (int joint = 0; joint < 7; ++joint)
    target.positions(joint) = std::clamp(target.positions(joint), limits(joint, 0) + control_margin,
                                         limits(joint, 1) - control_margin);
  target.time_from_start = std::chrono::nanoseconds(static_cast<long long>(std::llround(dt * 1e9)));
  return target;
}
}  // namespace core
