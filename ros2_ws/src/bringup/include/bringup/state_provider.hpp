#pragma once

#include <interfaces/msg/grasp_contact.hpp>
#include <interfaces/msg/tracked_rigid_body_array.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <map>
#include <mutex>
#include <optional>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <stdexcept>
#include <string>

#include "motion/panda_kinematics.hpp"
#include "core/config.hpp"
#include "core/state.hpp"

namespace bringup {

class StateUnavailable : public std::runtime_error {
 public:
  using std::runtime_error::runtime_error;
};

class InvalidStateData : public std::runtime_error {
 public:
  using std::runtime_error::runtime_error;
};

class StateProvider {
 public:
  explicit StateProvider(const core::AppConfig &config);

  void accept(const sensor_msgs::msg::JointState &message);
  void accept(const interfaces::msg::TrackedRigidBodyArray &message);
  void accept(const interfaces::msg::GraspContact &message);
  void accept(const geometry_msgs::msg::WrenchStamped &message);
  void accept_collision(const std_msgs::msg::Bool &message);
  [[nodiscard]] bool clear_latched_faults();

  [[nodiscard]] core::WorldSnapshot read(double now,
                                                                double joint_max_age = 0.05,
                                                                double body_max_age = 0.15,
                                                                double contact_max_age = 0.05,
                                                                double wrench_max_age = 0.05);
  [[nodiscard]] double wrench_norm() const;
  [[nodiscard]] bool collision_latched() const;
  [[nodiscard]] bool invalid_sensor_latched() const;

 private:
  core::AppConfig config_;
  motion::PandaKinematics kinematics_;
  mutable std::mutex mutex_;
  std::optional<sensor_msgs::msg::JointState> joint_state_;
  std::map<std::string, interfaces::msg::TrackedRigidBody> bodies_;
  std::optional<interfaces::msg::GraspContact> contact_;
  std::optional<geometry_msgs::msg::WrenchStamped> wrench_;
  bool collision_latched_{false};
  bool collision_asserted_{false};
  bool invalid_sensor_latched_{false};
  bool wrench_sample_valid_{false};
  bool grasp_latched_{false};
  std::optional<double> bilateral_contact_since_;
  bool bilateral_contact_ready_{false};
};

}  // namespace bringup
