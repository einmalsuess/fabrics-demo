#pragma once

#include <Eigen/Core>
#include <cmath>
#include <string>
#include <unordered_set>
#include <vector>

#include "motion/errors.hpp"

namespace motion {

using JointVector = Eigen::Matrix<double, 7, 1>;
using JointLimits = Eigen::Matrix<double, 7, 2>;
using Vector3 = Eigen::Vector3d;

inline bool finite(const Eigen::Ref<const Eigen::MatrixXd> &value) {
  return value.array().isFinite().all();
}

struct DynamicObstacle {
  std::string id;
  Vector3 center{Vector3::Zero()};
  Vector3 velocity{Vector3::Zero()};
  Vector3 acceleration{Vector3::Zero()};
  double radius{0.0};

  [[nodiscard]] bool finite() const {
    return !id.empty() && center.array().isFinite().all() && velocity.array().isFinite().all() &&
           acceleration.array().isFinite().all() && std::isfinite(radius) && radius > 0.0;
  }
};

struct DynamicReference {
  Vector3 position{Vector3::Zero()};
  Vector3 velocity{Vector3::Zero()};
  Vector3 acceleration{Vector3::Zero()};
  double position_weight{1.0};
  double orientation_weight{1.0};

  [[nodiscard]] bool finite() const {
    return position.array().isFinite().all() && velocity.array().isFinite().all() &&
           acceleration.array().isFinite().all() && std::isfinite(position_weight) &&
           std::isfinite(orientation_weight) && position_weight >= 0.0 && orientation_weight >= 0.0;
  }
};

struct PlannerConfig {
  double time_step{0.0};
  double body_radius{0.0};
  double hand_radius{0.0};
  double payload_hand_radius{0.0};
  double minimum_clearance{0.0};
  double dynamic_obstacle_buffer{0.0};
  double table_hand_radius{0.0};
  JointVector velocity_limits{JointVector::Zero()};
  JointLimits joint_limits{JointLimits::Zero()};
  std::vector<std::string> collision_links;

  void validate() const {
    if (!std::isfinite(time_step) || time_step <= 0.0 || !std::isfinite(body_radius) ||
        body_radius <= 0.0 || !std::isfinite(hand_radius) || hand_radius <= 0.0 ||
        !std::isfinite(payload_hand_radius) || payload_hand_radius <= 0.0 ||
        !std::isfinite(minimum_clearance) || minimum_clearance < 0.0 ||
        !std::isfinite(dynamic_obstacle_buffer) || dynamic_obstacle_buffer < 0.0 ||
        !std::isfinite(table_hand_radius) || table_hand_radius <= 0.0 ||
        !velocity_limits.array().isFinite().all() || (velocity_limits.array() <= 0.0).any() ||
        !joint_limits.array().isFinite().all() ||
        (joint_limits.col(0).array() >= joint_limits.col(1).array()).any()) {
      throw FabricConfigurationError("planner configuration has invalid numeric limits");
    }
    if (collision_links.empty()) {
      throw FabricConfigurationError("at least one collision link is required");
    }
    std::unordered_set<std::string> unique;
    for (const auto &link : collision_links) {
      if (link.empty() || !unique.insert(link).second) {
        throw FabricConfigurationError("collision links must be non-empty and unique");
      }
    }
  }
};

struct PlannerInput {
  JointVector q{JointVector::Zero()};
  JointVector qdot{JointVector::Zero()};
  DynamicReference reference;
  std::vector<DynamicObstacle> obstacles;
  bool payload_attached{false};
  bool table_protection{true};

  [[nodiscard]] bool finite() const {
    if (!q.array().isFinite().all() || !qdot.array().isFinite().all() || !reference.finite()) {
      return false;
    }
    std::unordered_set<std::string> unique;
    for (const auto &obstacle : obstacles) {
      if (!obstacle.finite() || !unique.insert(obstacle.id).second) {
        return false;
      }
    }
    return true;
  }
};

struct PlannerOutput {
  JointVector velocity{JointVector::Zero()};
  bool table_guard_active{false};

  [[nodiscard]] bool finite() const { return velocity.array().isFinite().all(); }
};

}  // namespace motion
