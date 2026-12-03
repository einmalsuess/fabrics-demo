#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <interfaces/msg/grasp_contact.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <memory>
#include <mujoco_ros2_control_plugins/mujoco_ros2_control_plugins_base.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <string>
#include <unordered_set>

namespace simulation {
namespace {
builtin_interfaces::msg::Time sim_stamp(double seconds) {
  const auto nanoseconds = static_cast<int64_t>(std::llround(seconds * 1.0e9));
  return rclcpp::Time(nanoseconds, RCL_ROS_TIME);
}
}  // namespace

class ContactPlugin : public mujoco_ros2_control_plugins::MuJoCoROS2ControlPluginBase {
 public:
  bool init(rclcpp::Node::SharedPtr node, const mjModel *model, mjData *) override {
    node_ = std::move(node);
    const std::string prefix = "mujoco_plugins." + node_->get_sub_namespace() + ".";
    publish_rate_ = node_->get_parameter_or(prefix + "publish_rate", 500.0);
    publisher_ = node_->create_publisher<interfaces::msg::GraspContact>(
        "/grasp_contact", 10);
    collision_publisher_ = node_->create_publisher<std_msgs::msg::Bool>("/robot_collision", 10);
    external_wrench_publisher_ = node_->create_publisher<geometry_msgs::msg::WrenchStamped>(
        "/sim/sensors/wrist/external_wrench", 10);
    target_body_ = mj_name2id(model, mjOBJ_BODY, "target_object");
    left_body_ = mj_name2id(model, mjOBJ_BODY, "left_finger");
    right_body_ = mj_name2id(model, mjOBJ_BODY, "right_finger");
    grasp_site_ = mj_name2id(model, mjOBJ_SITE, "grasp");
    wrist_bodies_ = {left_body_, right_body_, mj_name2id(model, mjOBJ_BODY, "hand")};
    obstacle_body_ = mj_name2id(model, mjOBJ_BODY, "dynamic_obstacle");
    for (const char *name : {"link0", "link1", "link2", "link3", "link4", "link5", "link6", "link7",
                             "hand", "left_finger", "right_finger"}) {
      const int id = mj_name2id(model, mjOBJ_BODY, name);
      if (id >= 0) {
        robot_bodies_.insert(id);
      }
    }
    return target_body_ >= 0 && left_body_ >= 0 && right_body_ >= 0 && obstacle_body_ >= 0 &&
           grasp_site_ >= 0 && wrist_bodies_.count(-1) == 0 && publish_rate_ > 0.0;
  }

  void update(const mjModel *model, mjData *data) override {
    if (data->time - last_publish_time_ + 1.0e-12 < 1.0 / publish_rate_) {
      return;
    }
    last_publish_time_ = data->time;
    bool left_contact = false;
    bool right_contact = false;
    double total_normal_force = 0.0;
    bool robot_collision = false;
    std::array<double, 3> external_force{};
    std::array<double, 3> external_torque{};
    for (int index = 0; index < data->ncon; ++index) {
      const auto &contact = data->contact[index];
      const int first_body = model->geom_bodyid[contact.geom[0]];
      const int second_body = model->geom_bodyid[contact.geom[1]];
      const auto touches = [first_body, second_body](int first, int second) {
        return (first_body == first && second_body == second) ||
               (first_body == second && second_body == first);
      };
      const bool is_left = touches(left_body_, target_body_);
      const bool is_right = touches(right_body_, target_body_);
      robot_collision = robot_collision ||
                        ((first_body == obstacle_body_ && robot_bodies_.count(second_body) > 0) ||
                         (second_body == obstacle_body_ && robot_bodies_.count(first_body) > 0));
      const bool first_wrist = wrist_bodies_.count(first_body) > 0;
      const bool second_wrist = wrist_bodies_.count(second_body) > 0;
      const bool self_contact =
          robot_bodies_.count(first_body) > 0 && robot_bodies_.count(second_body) > 0;
      const bool modeled_grasp_contact = is_left || is_right;
      if ((first_wrist != second_wrist) && !self_contact && !modeled_grasp_contact) {
        std::array<mjtNum, 6> contact_wrench{};
        mj_contactForce(model, data, index, contact_wrench.data());
        const double sign = first_wrist ? 1.0 : -1.0;
        std::array<double, 3> world_force{};
        std::array<double, 3> world_torque{};
        for (int world_axis = 0; world_axis < 3; ++world_axis) {
          for (int contact_axis = 0; contact_axis < 3; ++contact_axis) {
            world_force[world_axis] +=
                sign * contact.frame[3 * contact_axis + world_axis] * contact_wrench[contact_axis];
            world_torque[world_axis] += sign * contact.frame[3 * contact_axis + world_axis] *
                                        contact_wrench[3 + contact_axis];
          }
          external_force[world_axis] += world_force[world_axis];
          external_torque[world_axis] += world_torque[world_axis];
        }
        const double *sensor_position = data->site_xpos + 3 * grasp_site_;
        const std::array<double, 3> lever{
            contact.pos[0] - sensor_position[0],
            contact.pos[1] - sensor_position[1],
            contact.pos[2] - sensor_position[2],
        };
        external_torque[0] += lever[1] * world_force[2] - lever[2] * world_force[1];
        external_torque[1] += lever[2] * world_force[0] - lever[0] * world_force[2];
        external_torque[2] += lever[0] * world_force[1] - lever[1] * world_force[0];
      }
      if (!is_left && !is_right) {
        continue;
      }
      std::array<mjtNum, 6> force{};
      mj_contactForce(model, data, index, force.data());
      total_normal_force += std::abs(force[0]);
      left_contact = left_contact || is_left;
      right_contact = right_contact || is_right;
    }

    interfaces::msg::GraspContact message;
    message.header.stamp = sim_stamp(data->time);
    message.header.frame_id = "panda_hand";
    message.left_contact = left_contact;
    message.right_contact = right_contact;
    message.estimated_grip_force = static_cast<float>(total_normal_force);
    message.confidence = static_cast<float>(std::clamp(total_normal_force / 5.0, 0.0, 1.0));
    message.valid = true;
    publisher_->publish(message);
    std_msgs::msg::Bool collision_message;
    collision_message.data = robot_collision;
    collision_publisher_->publish(collision_message);
    geometry_msgs::msg::WrenchStamped external_wrench;
    external_wrench.header.stamp = node_->get_clock()->now();
    external_wrench.header.frame_id = "world";
    external_wrench.wrench.force.x = external_force[0];
    external_wrench.wrench.force.y = external_force[1];
    external_wrench.wrench.force.z = external_force[2];
    external_wrench.wrench.torque.x = external_torque[0];
    external_wrench.wrench.torque.y = external_torque[1];
    external_wrench.wrench.torque.z = external_torque[2];
    external_wrench_publisher_->publish(external_wrench);
  }

  void cleanup() override {
    publisher_.reset();
    collision_publisher_.reset();
    external_wrench_publisher_.reset();
  }

 private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<interfaces::msg::GraspContact>::SharedPtr publisher_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr collision_publisher_;
  rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr external_wrench_publisher_;
  std::unordered_set<int> robot_bodies_;
  std::unordered_set<int> wrist_bodies_;
  int target_body_{-1};
  int left_body_{-1};
  int right_body_{-1};
  int obstacle_body_{-1};
  int grasp_site_{-1};
  double publish_rate_{500.0};
  double last_publish_time_{-1.0};
};
}  // namespace simulation

PLUGINLIB_EXPORT_CLASS(simulation::ContactPlugin,
                       mujoco_ros2_control_plugins::MuJoCoROS2ControlPluginBase)
