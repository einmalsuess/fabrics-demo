#pragma once

#include <chrono>
#include <string>
#include <vector>

#include "core/config.hpp"

namespace core {
struct TrajectoryTarget {
  std::vector<std::string> joint_names;
  motion::JointVector positions;
  std::chrono::nanoseconds time_from_start;
};
[[nodiscard]] motion::JointVector integrate_arm_target(
    const motion::JointVector &, const motion::JointVector &,
    const motion::JointVector &, double, const motion::JointLimits &,
    double maximum_tracking_error = 0.05, double control_margin = 0.02);
[[nodiscard]] TrajectoryTarget build_short_trajectory_target(
    const motion::JointVector &, const motion::JointVector &, double,
    const motion::JointVector &, const motion::JointLimits &,
    double control_margin = 0.08);
}  // namespace core
