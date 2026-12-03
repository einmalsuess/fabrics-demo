#pragma once

#include <controller_manager_msgs/srv/list_controllers.hpp>
#include <controller_manager_msgs/srv/list_hardware_components.hpp>
#include <optional>
#include <string>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <utility>
#include <vector>

#include "core/state.hpp"

namespace bringup {

using NamedState = std::pair<std::string, std::string>;

// The ROS timer sets the rate; reject duplicate clock ticks without quantizing dt.
[[nodiscard]] std::optional<double> elapsed_control_step(double now, double period,
                                                         std::optional<double> &previous);

[[nodiscard]] std::vector<NamedState> controller_states(
    const controller_manager_msgs::srv::ListControllers::Response &response);
[[nodiscard]] std::vector<NamedState> hardware_states(
    const controller_manager_msgs::srv::ListHardwareComponents::Response &response);

[[nodiscard]] bool control_plane_is_ready(const std::vector<NamedState> &controllers,
                                          const std::vector<NamedState> &hardware_components);
[[nodiscard]] bool control_plane_is_ready(
    const std::vector<NamedState> &controllers, const std::vector<NamedState> &hardware_components,
    const std::vector<std::string> &required_controllers,
    const std::vector<std::string> &required_hardware_components);
[[nodiscard]] bool control_plane_is_ready(const std::vector<NamedState> &controllers,
                                          const std::vector<NamedState> &hardware_components,
                                          double now, std::optional<double> controllers_observed_at,
                                          std::optional<double> hardware_observed_at,
                                          double maximum_age);
[[nodiscard]] bool control_plane_is_ready(
    const std::vector<NamedState> &controllers, const std::vector<NamedState> &hardware_components,
    const std::vector<std::string> &required_controllers,
    const std::vector<std::string> &required_hardware_components, double now,
    std::optional<double> controllers_observed_at, std::optional<double> hardware_observed_at,
    double maximum_age);
[[nodiscard]] bool safety_stop_requires_reset(const std::string &reason);
[[nodiscard]] std::optional<core::WorldSnapshot> select_hold_snapshot(
    const std::optional<core::WorldSnapshot> &current,
    const std::optional<core::WorldSnapshot> &last_coherent);
[[nodiscard]] std::vector<motion::DynamicObstacle> extract_obstacles(
    const core::WorldSnapshot &snapshot, double radius);
[[nodiscard]] trajectory_msgs::msg::JointTrajectory build_short_trajectory(
    const motion::JointVector &q, const motion::JointVector &qdot,
    double dt, const motion::JointVector &velocity_limits,
    const motion::JointLimits &joint_limits, double control_margin = 0.08);

}  // namespace bringup
