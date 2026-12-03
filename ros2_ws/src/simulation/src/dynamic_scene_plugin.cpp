#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <mujoco_ros2_control_plugins/mujoco_ros2_control_plugins_base.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <vector>

namespace simulation {
class DynamicScenePlugin : public mujoco_ros2_control_plugins::MuJoCoROS2ControlPluginBase {
 public:
  bool init(rclcpp::Node::SharedPtr node, const mjModel *model, mjData *) override {
    node_ = std::move(node);
    model_ = model;
    const std::string prefix = "mujoco_plugins." + node_->get_sub_namespace() + ".";
    object_center_ = vector_parameter(prefix + "object_center", {0.5, 0.0, 0.02});
    obstacle_origin_ = vector_parameter(prefix + "obstacle_origin", {0.58, 0.25, 0.18});
    obstacle_axis_ = vector_parameter(prefix + "obstacle_axis", {0.0, -1.0, 0.0});
    obstacle_trajectory_ =
        node_->get_parameter_or(prefix + "obstacle_trajectory", std::string{"linear_clamped"});
    object_amplitude_ = node_->get_parameter_or(prefix + "object_amplitude", 0.25);
    object_speed_ = node_->get_parameter_or(prefix + "object_speed", 0.030);
    object_initial_y_ = node_->get_parameter_or(prefix + "object_initial_y", -0.20);
    obstacle_amplitude_ = node_->get_parameter_or(prefix + "obstacle_amplitude", 0.75);
    obstacle_speed_ = node_->get_parameter_or(prefix + "obstacle_speed", 0.12);
    drive_kp_ = node_->get_parameter_or(prefix + "object_drive_kp", 50.0);
    drive_kd_ = node_->get_parameter_or(prefix + "object_drive_kd", 8.0);
    maximum_force_ = node_->get_parameter_or(prefix + "object_max_force", 3.0);
    if (obstacle_trajectory_ != "linear_clamped" && obstacle_trajectory_ != "linear_ping_pong" &&
        obstacle_trajectory_ != "linear_continuous") {
      return false;
    }

    if (obstacle_trajectory_ == "linear_continuous" &&
        (!std::isfinite(obstacle_speed_) || obstacle_speed_ <= 0.0)) {
      return false;
    }

    if (obstacle_trajectory_ == "linear_ping_pong" &&
        (!std::isfinite(obstacle_amplitude_) || obstacle_amplitude_ <= 0.0 ||
         !std::isfinite(obstacle_speed_) || obstacle_speed_ <= 0.0)) {
      return false;
    }

    const double axis_norm =
        std::sqrt(obstacle_axis_[0] * obstacle_axis_[0] + obstacle_axis_[1] * obstacle_axis_[1] +
                  obstacle_axis_[2] * obstacle_axis_[2]);
    if (axis_norm <= 1.0e-12) {
      return false;
    }
    for (double &value : obstacle_axis_) {
      value /= axis_norm;
    }
    object_phase_ = std::asin(std::clamp(object_initial_y_ / object_amplitude_, -1.0, 1.0));
    target_body_ = mj_name2id(model, mjOBJ_BODY, "target_object");
    target_joint_ = mj_name2id(model, mjOBJ_JOINT, "target_free");
    target_dof_ = target_joint_ >= 0 ? model->jnt_dofadr[target_joint_] : -1;
    obstacle_body_ = mj_name2id(model, mjOBJ_BODY, "dynamic_obstacle");
    obstacle_mocap_ = obstacle_body_ >= 0 ? model->body_mocapid[obstacle_body_] : -1;
    left_body_ = mj_name2id(model, mjOBJ_BODY, "left_finger");
    right_body_ = mj_name2id(model, mjOBJ_BODY, "right_finger");
    hand_body_ = mj_name2id(model, mjOBJ_BODY, "hand");
    grasp_equality_ = mj_name2id(model, mjOBJ_EQUALITY, "grasp_weld");
    const int gripper_joint = mj_name2id(model, mjOBJ_JOINT, "finger_joint1");
    gripper_qpos_ = gripper_joint >= 0 ? model->jnt_qposadr[gripper_joint] : -1;
    return target_body_ >= 0 && target_joint_ >= 0 && obstacle_mocap_ >= 0 && left_body_ >= 0 &&
           right_body_ >= 0 && hand_body_ >= 0 && grasp_equality_ >= 0 && gripper_qpos_ >= 0;
  }

  void pre_step(mjData *data) override {
    if (!initialized_) {
      const int address = model_->jnt_qposadr[target_joint_];
      const auto desired = object_position(0.0);
      data->qpos[address] = desired[0];
      data->qpos[address + 1] = desired[1];
      data->qpos[address + 2] = desired[2];
      data->qpos[address + 3] = 1.0;
      data->qpos[address + 4] = 0.0;
      data->qpos[address + 5] = 0.0;
      data->qpos[address + 6] = 0.0;
      initialized_ = true;
    }
    if (data->time < 0.05) {
      const auto desired_velocity = object_velocity(data->time);
      data->qvel[target_dof_] = desired_velocity[0];
      data->qvel[target_dof_ + 1] = desired_velocity[1];
      data->qvel[target_dof_ + 2] = desired_velocity[2];
    }
    update_obstacle(data);
    update_object_drive(model_, data);
    update_grasp_constraint(data);
  }

  void cleanup() override {}

 private:
  std::array<double, 3> vector_parameter(const std::string &name,
                                         const std::array<double, 3> &fallback) {
    const auto values =
        node_->get_parameter_or(name, std::vector<double>{fallback[0], fallback[1], fallback[2]});
    if (values.size() != 3) {
      throw std::runtime_error(name + " must contain three values");
    }
    return {values[0], values[1], values[2]};
  }

  std::array<double, 3> object_position(double time) const {
    const double omega = object_speed_ / object_amplitude_;
    auto result = object_center_;
    result[1] += object_amplitude_ * std::sin(omega * time + object_phase_);
    return result;
  }

  std::array<double, 3> object_velocity(double time) const {
    const double omega = object_speed_ / object_amplitude_;
    return {0.0, object_amplitude_ * omega * std::cos(omega * time + object_phase_), 0.0};
  }

  void update_obstacle(mjData *data) const {
    const double distance = obstacle_speed_ * data->time;
    double offset = distance;
    if (obstacle_trajectory_ == "linear_clamped") {
      offset = std::min(obstacle_amplitude_, distance);
    } else if (obstacle_trajectory_ == "linear_ping_pong") {
      const double cycle_distance = 2.0 * obstacle_amplitude_;
      const double progress = std::fmod(distance, cycle_distance);
      offset = std::min(progress, cycle_distance - progress);
    }
    for (int axis = 0; axis < 3; ++axis) {
      data->mocap_pos[3 * obstacle_mocap_ + axis] =
          obstacle_origin_[axis] + obstacle_axis_[axis] * offset;
    }
    data->mocap_quat[4 * obstacle_mocap_] = 1.0;
    data->mocap_quat[4 * obstacle_mocap_ + 1] = 0.0;
    data->mocap_quat[4 * obstacle_mocap_ + 2] = 0.0;
    data->mocap_quat[4 * obstacle_mocap_ + 3] = 0.0;
  }

  void update_object_drive(const mjModel *model, mjData *data) {
    bool left = false;
    bool right = false;
    for (int index = 0; index < data->ncon; ++index) {
      const int first = model->geom_bodyid[data->contact[index].geom[0]];
      const int second = model->geom_bodyid[data->contact[index].geom[1]];
      const auto touches = [first, second](int a, int b) {
        return (first == a && second == b) || (first == b && second == a);
      };
      left = left || touches(target_body_, left_body_);
      right = right || touches(target_body_, right_body_);
    }
    bilateral_contact_ = left && right;
    drive_enabled_ = drive_enabled_ && !bilateral_contact_;
    std::fill_n(data->xfrc_applied + 6 * target_body_, 6, 0.0);
    if (!drive_enabled_) {
      return;
    }

    const auto desired_position = object_position(data->time + model->opt.timestep);
    const auto desired_velocity = object_velocity(data->time + model->opt.timestep);
    std::array<mjtNum, 6> velocity{};
    mj_objectVelocity(model, data, mjOBJ_BODY, target_body_, velocity.data(), 0);
    std::array<double, 2> force{};
    for (int axis = 0; axis < 2; ++axis) {
      force[axis] = drive_kp_ * (desired_position[axis] - data->xpos[3 * target_body_ + axis]) +
                    drive_kd_ * (desired_velocity[axis] - velocity[3 + axis]);
    }
    const double norm = std::hypot(force[0], force[1]);
    if (norm > maximum_force_) {
      force[0] *= maximum_force_ / norm;
      force[1] *= maximum_force_ / norm;
    }
    data->xfrc_applied[6 * target_body_] = force[0];
    data->xfrc_applied[6 * target_body_ + 1] = force[1];
    for (int axis = 0; axis < 3; ++axis) {
      const double orientation_error = std::copysign(1.0, data->xquat[4 * target_body_]) *
                                       data->xquat[4 * target_body_ + 1 + axis];
      data->xfrc_applied[6 * target_body_ + 3 + axis] =
          std::clamp(-0.32 * orientation_error - 0.025 * velocity[axis], -0.05, 0.05);
    }
  }

  void update_grasp_constraint(mjData *data) {
    const double step = model_->opt.timestep;
    if (!grasp_active_) {
      contact_time_ = bilateral_contact_ ? contact_time_ + step : 0.0;
      if (contact_time_ >= 0.02 && data->qpos[gripper_qpos_] <= 0.025) {
        std::array<mjtNum, 9> hand_rotation{};
        std::array<mjtNum, 9> object_rotation{};
        std::copy_n(data->xmat + 9 * hand_body_, 9, hand_rotation.begin());
        std::copy_n(data->xmat + 9 * target_body_, 9, object_rotation.begin());
        std::array<mjtNum, 9> relative_rotation{};
        for (int row = 0; row < 3; ++row) {
          for (int column = 0; column < 3; ++column) {
            relative_rotation[3 * row + column] = 0.0;
            for (int index = 0; index < 3; ++index) {
              relative_rotation[3 * row + column] +=
                  hand_rotation[3 * index + row] * object_rotation[3 * index + column];
            }
          }
        }
        auto *equality = model_->eq_data + mjNEQDATA * grasp_equality_;
        for (int axis = 0; axis < 3; ++axis) {
          equality[3 + axis] =
              hand_rotation[axis] * (data->xpos[3 * target_body_] - data->xpos[3 * hand_body_]) +
              hand_rotation[3 + axis] *
                  (data->xpos[3 * target_body_ + 1] - data->xpos[3 * hand_body_ + 1]) +
              hand_rotation[6 + axis] *
                  (data->xpos[3 * target_body_ + 2] - data->xpos[3 * hand_body_ + 2]);
        }
        mju_mat2Quat(equality + 6, relative_rotation.data());
        data->eq_active[grasp_equality_] = 1;
        grasp_active_ = true;
      }
    } else if (data->qpos[gripper_qpos_] >= 0.03) {
      release_time_ += step;
      if (release_time_ >= 0.2) {
        data->eq_active[grasp_equality_] = 0;
        grasp_active_ = false;
      }
    } else {
      release_time_ = 0.0;
    }
  }

  rclcpp::Node::SharedPtr node_;
  const mjModel *model_{nullptr};
  std::array<double, 3> object_center_{};
  std::array<double, 3> obstacle_origin_{};
  std::array<double, 3> obstacle_axis_{};
  std::string obstacle_trajectory_{"linear_clamped"};
  int target_body_{-1};
  int target_joint_{-1};
  int target_dof_{-1};
  int obstacle_body_{-1};
  int obstacle_mocap_{-1};
  int left_body_{-1};
  int right_body_{-1};
  int hand_body_{-1};
  int grasp_equality_{-1};
  int gripper_qpos_{-1};
  double object_amplitude_{0.25};
  double object_speed_{0.030};
  double object_initial_y_{-0.2};
  double object_phase_{0.0};
  double obstacle_amplitude_{0.75};
  double obstacle_speed_{0.12};
  double drive_kp_{50.0};
  double drive_kd_{8.0};
  double maximum_force_{3.0};
  bool initialized_{false};
  bool drive_enabled_{true};
  bool bilateral_contact_{false};
  bool grasp_active_{false};
  double contact_time_{0.0};
  double release_time_{0.0};
};
}  // namespace simulation

PLUGINLIB_EXPORT_CLASS(simulation::DynamicScenePlugin,
                       mujoco_ros2_control_plugins::MuJoCoROS2ControlPluginBase)
