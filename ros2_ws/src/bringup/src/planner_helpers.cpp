#include "bringup/planner_helpers.hpp"

#include <algorithm>
#include <cmath>
#include <set>
#include <stdexcept>

#include "core/command_adapter.hpp"

namespace bringup {

std::optional<double> elapsed_control_step(double now, double period,
                                           std::optional<double> &previous) {
  if (!std::isfinite(now) || !std::isfinite(period) || period <= 0.)
    throw std::invalid_argument("invalid control clock");
  if (!previous || now < *previous) {
    previous = now;
    return std::nullopt;
  }
  const double elapsed = now - *previous;
  if (elapsed <= 1e-12) return std::nullopt;
  previous = now;
  return elapsed;
}

std::vector<NamedState> controller_states(
    const controller_manager_msgs::srv::ListControllers::Response &response) {
  std::vector<NamedState> result;
  result.reserve(response.controller.size());
  for (const auto &controller : response.controller) {
    result.emplace_back(controller.name, controller.state);
  }
  return result;
}

std::vector<NamedState> hardware_states(
    const controller_manager_msgs::srv::ListHardwareComponents::Response &response) {
  std::vector<NamedState> result;
  result.reserve(response.component.size());
  for (const auto &component : response.component) {
    result.emplace_back(component.name, component.state.label);
  }
  return result;
}

bool control_plane_is_ready(const std::vector<NamedState> &controllers,
                            const std::vector<NamedState> &hardware_components) {
  return control_plane_is_ready(controllers, hardware_components,
                                {"arm_controller", "gripper_controller"}, {"PandaSystem"});
}

bool control_plane_is_ready(const std::vector<NamedState> &controllers,
                            const std::vector<NamedState> &hardware_components,
                            const std::vector<std::string> &required_controllers,
                            const std::vector<std::string> &required_hardware_components) {
  std::set<std::string> active;
  for (const auto &[name, state] : controllers) {
    if (state == "active") active.insert(name);
  }
  std::set<std::string> active_hardware;
  for (const auto &[name, state] : hardware_components) {
    if (state == "active") active_hardware.insert(name);
  }
  return !required_controllers.empty() && !required_hardware_components.empty() &&
         std::all_of(required_controllers.begin(), required_controllers.end(),
                     [&](const std::string &name) { return active.count(name) != 0; }) &&
         std::all_of(required_hardware_components.begin(), required_hardware_components.end(),
                     [&](const std::string &name) { return active_hardware.count(name) != 0; });
}

bool control_plane_is_ready(const std::vector<NamedState> &controllers,
                            const std::vector<NamedState> &hardware_components, double now,
                            std::optional<double> controllers_observed_at,
                            std::optional<double> hardware_observed_at, double maximum_age) {
  return control_plane_is_ready(controllers, hardware_components,
                                {"arm_controller", "gripper_controller"}, {"PandaSystem"}, now,
                                controllers_observed_at, hardware_observed_at, maximum_age);
}

bool control_plane_is_ready(const std::vector<NamedState> &controllers,
                            const std::vector<NamedState> &hardware_components,
                            const std::vector<std::string> &required_controllers,
                            const std::vector<std::string> &required_hardware_components,
                            double now, std::optional<double> controllers_observed_at,
                            std::optional<double> hardware_observed_at, double maximum_age) {
  if (!std::isfinite(now) || !std::isfinite(maximum_age) || maximum_age <= 0. ||
      !controllers_observed_at || !hardware_observed_at ||
      !std::isfinite(*controllers_observed_at) || !std::isfinite(*hardware_observed_at)) {
    return false;
  }
  const double controllers_age = now - *controllers_observed_at;
  const double hardware_age = now - *hardware_observed_at;
  if (controllers_age < 0. || hardware_age < 0. || controllers_age > maximum_age ||
      hardware_age > maximum_age) {
    return false;
  }
  return control_plane_is_ready(controllers, hardware_components, required_controllers,
                                required_hardware_components);
}

bool safety_stop_requires_reset(const std::string &reason) { return reason != "CLEARANCE_GUARD"; }

std::optional<core::WorldSnapshot> select_hold_snapshot(
    const std::optional<core::WorldSnapshot> &current,
    const std::optional<core::WorldSnapshot> &last_coherent) {
  return current ? current : last_coherent;
}

std::vector<motion::DynamicObstacle> extract_obstacles(
    const core::WorldSnapshot &snapshot, double radius) {
  if (!std::isfinite(radius) || radius <= 0.) {
    throw std::invalid_argument("obstacle radius must be finite and positive");
  }
  std::vector<motion::DynamicObstacle> result;
  for (std::size_t index = 0; index < snapshot.obstacles.size(); ++index) {
    const auto &body = snapshot.obstacles[index];
    if (!body.valid) continue;
    result.push_back({"tracked_" + std::to_string(index), body.position, body.linear_velocity,
                      body.linear_acceleration, radius});
  }
  return result;
}

trajectory_msgs::msg::JointTrajectory build_short_trajectory(
    const motion::JointVector &q, const motion::JointVector &qdot,
    double dt, const motion::JointVector &velocity_limits,
    const motion::JointLimits &joint_limits, double control_margin) {
  core::TrajectoryTarget target;
  try {
    target = core::build_short_trajectory_target(
        q, qdot, dt, velocity_limits, joint_limits, control_margin);
  } catch (const core::StateError &error) {
    throw std::invalid_argument(error.what());
  }
  trajectory_msgs::msg::JointTrajectory result;
  result.joint_names = target.joint_names;
  trajectory_msgs::msg::JointTrajectoryPoint point;
  point.positions.assign(target.positions.data(),
                         target.positions.data() + target.positions.size());
  const auto nanoseconds = target.time_from_start.count();
  point.time_from_start.sec = static_cast<std::int32_t>(nanoseconds / 1000000000LL);
  point.time_from_start.nanosec = static_cast<std::uint32_t>(nanoseconds % 1000000000LL);
  result.points.push_back(std::move(point));
  return result;
}

}  // namespace bringup
