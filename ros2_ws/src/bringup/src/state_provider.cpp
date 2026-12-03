#include "bringup/state_provider.hpp"

#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>
#include <set>
#include <vector>

namespace bringup {
namespace {

double seconds(const builtin_interfaces::msg::Time &stamp) {
  return static_cast<double>(stamp.sec) + static_cast<double>(stamp.nanosec) * 1e-9;
}

void require_fresh(double now, double stamp, double maximum_age, const char *name) {
  const double age = now - stamp;
  if (!std::isfinite(now) || !std::isfinite(stamp) || !std::isfinite(maximum_age) ||
      maximum_age < 0. || age < -1e-6 || age > maximum_age) {
    throw StateUnavailable(std::string(name) + " is stale");
  }
}

core::RigidBodyState rigid_body(
    const interfaces::msg::TrackedRigidBody &message, double now,
    double stale_seconds) {
  using core::RigidBodyState;
  RigidBodyState result;
  result.measurement_time = seconds(message.source_stamp);
  result.position = {message.pose.position.x, message.pose.position.y, message.pose.position.z};
  result.orientation = {message.pose.orientation.w, message.pose.orientation.x,
                        message.pose.orientation.y, message.pose.orientation.z};
  result.linear_velocity = {message.twist.linear.x, message.twist.linear.y, message.twist.linear.z};
  result.angular_velocity = {message.twist.angular.x, message.twist.angular.y,
                             message.twist.angular.z};
  result.linear_acceleration = {message.accel.linear.x, message.accel.linear.y,
                                message.accel.linear.z};
  for (int row = 0; row < 3; ++row) {
    for (int column = 0; column < 3; ++column) {
      result.position_covariance(row, column) =
          message.position_covariance[static_cast<std::size_t>(row * 3 + column)];
    }
  }
  if (!result.position.array().isFinite().all() ||
      !result.orientation.coeffs().array().isFinite().all() || result.orientation.norm() < 1e-9 ||
      !result.linear_velocity.array().isFinite().all() ||
      !result.angular_velocity.array().isFinite().all() ||
      !result.linear_acceleration.array().isFinite().all() ||
      !result.position_covariance.array().isFinite().all() ||
      !result.position_covariance.isApprox(result.position_covariance.transpose(), 1e-10)) {
    throw StateUnavailable("tracked rigid body contains invalid numeric data");
  }
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(result.position_covariance);
  if (solver.info() != Eigen::Success || solver.eigenvalues().minCoeff() < -1e-12) {
    throw StateUnavailable("tracked rigid body covariance is not positive semidefinite");
  }
  result.orientation.normalize();
  const double age = now - result.measurement_time;
  result.valid = message.valid && age >= -1e-6 && age <= stale_seconds;
  return result;
}

}  // namespace

StateProvider::StateProvider(const core::AppConfig &config)
    : config_(config) {}

void StateProvider::accept(const sensor_msgs::msg::JointState &message) {
  std::lock_guard<std::mutex> lock(mutex_);
  joint_state_ = message;
}

void StateProvider::accept(
    const interfaces::msg::TrackedRigidBodyArray &message) {
  std::lock_guard<std::mutex> lock(mutex_);
  for (const auto &body : message.bodies) {
    if (body.object_id.empty()) continue;
    const auto existing = bodies_.find(body.object_id);
    if (existing == bodies_.end() ||
        seconds(body.source_stamp) >= seconds(existing->second.source_stamp)) {
      bodies_.insert_or_assign(body.object_id, body);
    }
  }
}

void StateProvider::accept(const interfaces::msg::GraspContact &message) {
  std::lock_guard<std::mutex> lock(mutex_);
  contact_ = message;
  const bool bilateral = message.valid && message.left_contact && message.right_contact;
  const double stamp = seconds(message.header.stamp);
  if (bilateral) {
    if (!bilateral_contact_since_) bilateral_contact_since_ = stamp;
    const double dwell = config_.grasp.contact_dwell_steps * config_.simulation.planner_dt;
    bilateral_contact_ready_ = stamp - *bilateral_contact_since_ + 1e-12 >= dwell;
  } else if (!grasp_latched_) {
    bilateral_contact_since_.reset();
    bilateral_contact_ready_ = false;
  }
}

void StateProvider::accept(const geometry_msgs::msg::WrenchStamped &message) {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto &force = message.wrench.force;
  const auto &torque = message.wrench.torque;
  if (!std::isfinite(force.x) || !std::isfinite(force.y) || !std::isfinite(force.z) ||
      !std::isfinite(torque.x) || !std::isfinite(torque.y) || !std::isfinite(torque.z)) {
    invalid_sensor_latched_ = true;
    wrench_sample_valid_ = false;
    return;
  }
  wrench_ = message;
  wrench_sample_valid_ = true;
}

void StateProvider::accept_collision(const std_msgs::msg::Bool &message) {
  std::lock_guard<std::mutex> lock(mutex_);
  collision_asserted_ = message.data;
  collision_latched_ = collision_latched_ || collision_asserted_;
}

bool StateProvider::clear_latched_faults() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (collision_asserted_ || !wrench_sample_valid_) return false;
  collision_latched_ = false;
  invalid_sensor_latched_ = false;
  return true;
}

bool StateProvider::collision_latched() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return collision_latched_;
}

bool StateProvider::invalid_sensor_latched() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return invalid_sensor_latched_;
}

double StateProvider::wrench_norm() const {
  std::lock_guard<std::mutex> lock(mutex_);
  if (invalid_sensor_latched_) {
    throw InvalidStateData("sensor stream contains non-finite wrench data");
  }
  if (!wrench_) return 0.;
  const auto &force = wrench_->wrench.force;
  return std::hypot(force.x, force.y, force.z);
}

core::WorldSnapshot StateProvider::read(double now, double joint_max_age,
                                                               double body_max_age,
                                                               double contact_max_age,
                                                               double wrench_max_age) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (invalid_sensor_latched_) {
    throw InvalidStateData("sensor stream contains non-finite wrench data");
  }
  if (!joint_state_) throw StateUnavailable("joint state is unavailable");
  if (!contact_) throw StateUnavailable("grasp contact is unavailable");
  if (!wrench_) throw StateUnavailable("wrench is unavailable");
  require_fresh(now, seconds(joint_state_->header.stamp), joint_max_age, "joint state");
  require_fresh(now, seconds(contact_->header.stamp), contact_max_age, "grasp contact");
  require_fresh(now, seconds(wrench_->header.stamp), wrench_max_age, "wrench");
  const auto target_it = bodies_.find("target_object");
  if (target_it == bodies_.end()) {
    throw StateUnavailable("target object state is unavailable");
  }

  std::map<std::string, std::size_t> indices;
  for (std::size_t index = 0; index < joint_state_->name.size(); ++index) {
    if (!indices.emplace(joint_state_->name[index], index).second) {
      throw StateUnavailable("joint state contains duplicate names");
    }
  }
  core::RobotState robot;
  for (int joint = 0; joint < 7; ++joint) {
    const std::string name = "panda_joint" + std::to_string(joint + 1);
    const auto found = indices.find(name);
    if (found == indices.end()) throw StateUnavailable("joint state missing: " + name);
    const auto index = found->second;
    if (index >= joint_state_->position.size()) {
      throw StateUnavailable("joint state position array is incomplete");
    }
    robot.q(joint) = joint_state_->position[index];
    robot.qdot(joint) = index < joint_state_->velocity.size() ? joint_state_->velocity[index] : 0.;
  }
  if (!robot.q.array().isFinite().all() || !robot.qdot.array().isFinite().all()) {
    throw StateUnavailable("joint state contains non-finite values");
  }
  double gripper_width = 0.;
  int finger_count = 0;
  for (const auto &[name, index] : indices) {
    if (name.find("finger_joint") == std::string::npos) continue;
    if (index >= joint_state_->position.size() || !std::isfinite(joint_state_->position[index])) {
      throw StateUnavailable("finger joint position is invalid");
    }
    gripper_width += joint_state_->position[index];
    ++finger_count;
  }
  if (finger_count == 1) gripper_width *= 2.;
  gripper_width = std::max(0., gripper_width);

  const auto target = rigid_body(target_it->second, now, body_max_age);
  std::vector<core::RigidBodyState> obstacles;
  for (const auto &[id, body] : bodies_) {
    if (id != "target_object") obstacles.push_back(rigid_body(body, now, body_max_age));
  }
  const Eigen::Vector3d hand =
      kinematics_.transform(robot.q, config_.fabrics.end_effector_link).block<3, 1>(0, 3);
  constexpr double horizon = 1e-3;
  const Eigen::Vector3d next_hand =
      kinematics_.transform(robot.q + horizon * robot.qdot, config_.fabrics.end_effector_link)
          .block<3, 1>(0, 3);
  const double relative_speed = (target.linear_velocity - (next_hand - hand) / horizon).norm();
  double minimum_clearance = 1.;
  double table_clearance = 1.;
  for (const auto &link : config_.fabrics.collision_links) {
    const Eigen::Vector3d position = kinematics_.transform(robot.q, link).block<3, 1>(0, 3);
    const double body_radius = link == config_.fabrics.end_effector_link
                                   ? config_.fabrics.normal_hand_radius
                                   : config_.fabrics.link_radius;
    table_clearance = std::min(table_clearance, position.z() - body_radius);
    for (const auto &obstacle : obstacles) {
      if (obstacle.valid) {
        minimum_clearance =
            std::min(minimum_clearance, (position - obstacle.position).norm() - body_radius -
                                            config_.dynamic_obstacles.radius);
      }
    }
  }
  const bool left = contact_->valid && contact_->left_contact;
  const bool right = contact_->valid && contact_->right_contact;
  if (bilateral_contact_ready_ && gripper_width <= .05) {
    grasp_latched_ = true;
  } else if (gripper_width >= .06) {
    grasp_latched_ = false;
    bilateral_contact_since_.reset();
    bilateral_contact_ready_ = false;
  }
  const bool supported = target.valid &&
                         target.position.z() <= config_.object.size.z() / 2. + .012 &&
                         target.linear_velocity.norm() <= config_.place.maximum_settling_speed;

  core::WorldSnapshot snapshot;
  snapshot.time = now;
  snapshot.robot = robot;
  snapshot.object = target;
  snapshot.obstacles = std::move(obstacles);
  snapshot.contacts = {left,      right,          collision_latched_, minimum_clearance,
                       supported, relative_speed, table_clearance};
  snapshot.gripper_width = gripper_width;
  snapshot.end_effector_position = hand;
  snapshot.grasp_constraint_active = grasp_latched_;
  snapshot.validate();
  return snapshot;
}

}  // namespace bringup
