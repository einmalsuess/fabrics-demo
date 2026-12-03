#include <mujoco/mujoco.h>

#include <array>
#include <cmath>
#include <interfaces/msg/tracked_rigid_body.hpp>
#include <interfaces/msg/tracked_rigid_body_array.hpp>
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

class GroundTruthPlugin : public mujoco_ros2_control_plugins::MuJoCoROS2ControlPluginBase {
 public:
  bool init(rclcpp::Node::SharedPtr node, const mjModel *model, mjData *) override {
    node_ = std::move(node);
    const std::string prefix = "mujoco_plugins." + node_->get_sub_namespace() + ".";
    publish_rate_ = node_->get_parameter_or(prefix + "publish_rate", 100.0);
    bodies_publisher_ =
        node_->create_publisher<interfaces::msg::TrackedRigidBodyArray>(
            "/sim/ground_truth/bodies", 10);
    collision_publisher_ =
        node_->create_publisher<std_msgs::msg::Bool>("/sim/ground_truth/forbidden_collision", 10);
    target_body_ = mj_name2id(model, mjOBJ_BODY, "target_object");
    obstacle_body_ = mj_name2id(model, mjOBJ_BODY, "dynamic_obstacle");
    for (const char *name : {"link0", "link1", "link2", "link3", "link4", "link5", "link6", "link7",
                             "hand", "left_finger", "right_finger"}) {
      const int id = mj_name2id(model, mjOBJ_BODY, name);
      if (id >= 0) {
        robot_bodies_.insert(id);
      }
    }
    return target_body_ >= 0 && obstacle_body_ >= 0 && publish_rate_ > 0.0;
  }

  void update(const mjModel *model, mjData *data) override {
    if (data->time - last_publish_time_ + 1.0e-12 < 1.0 / publish_rate_) {
      return;
    }
    const double previous_publish_time = last_publish_time_;
    last_publish_time_ = data->time;
    const auto stamp = sim_stamp(data->time);
    interfaces::msg::TrackedRigidBodyArray array;
    array.header.stamp = stamp;
    array.header.frame_id = "world";
    array.bodies.push_back(body_message(model, data, target_body_, "target_object", stamp));
    auto obstacle = body_message(model, data, obstacle_body_, "dynamic_obstacle", stamp);
    const std::array<double, 3> obstacle_position{data->xpos[3 * obstacle_body_],
                                                  data->xpos[3 * obstacle_body_ + 1],
                                                  data->xpos[3 * obstacle_body_ + 2]};
    if (have_obstacle_sample_ && data->time > previous_publish_time) {
      const double dt = data->time - previous_publish_time;
      obstacle.twist.linear.x = (obstacle_position[0] - previous_obstacle_position_[0]) / dt;
      obstacle.twist.linear.y = (obstacle_position[1] - previous_obstacle_position_[1]) / dt;
      obstacle.twist.linear.z = (obstacle_position[2] - previous_obstacle_position_[2]) / dt;
    }
    previous_obstacle_position_ = obstacle_position;
    have_obstacle_sample_ = true;
    array.bodies.push_back(obstacle);
    bodies_publisher_->publish(array);

    std_msgs::msg::Bool collision;
    collision.data = false;
    for (int index = 0; index < data->ncon; ++index) {
      const int first = model->geom_bodyid[data->contact[index].geom[0]];
      const int second = model->geom_bodyid[data->contact[index].geom[1]];
      if ((first == obstacle_body_ && robot_bodies_.count(second) > 0) ||
          (second == obstacle_body_ && robot_bodies_.count(first) > 0)) {
        collision.data = true;
        break;
      }
    }
    collision_publisher_->publish(collision);
  }

  void cleanup() override {
    bodies_publisher_.reset();
    collision_publisher_.reset();
  }

 private:
  static interfaces::msg::TrackedRigidBody body_message(
      const mjModel *, const mjData *data, int body_id, const std::string &object_id,
      const builtin_interfaces::msg::Time &stamp) {
    interfaces::msg::TrackedRigidBody result;
    result.header.stamp = stamp;
    result.source_stamp = stamp;
    result.header.frame_id = "world";
    result.object_id = object_id;
    result.pose.position.x = data->xpos[3 * body_id];
    result.pose.position.y = data->xpos[3 * body_id + 1];
    result.pose.position.z = data->xpos[3 * body_id + 2];
    result.pose.orientation.w = data->xquat[4 * body_id];
    result.pose.orientation.x = data->xquat[4 * body_id + 1];
    result.pose.orientation.y = data->xquat[4 * body_id + 2];
    result.pose.orientation.z = data->xquat[4 * body_id + 3];
    result.twist.angular.x = data->cvel[6 * body_id];
    result.twist.angular.y = data->cvel[6 * body_id + 1];
    result.twist.angular.z = data->cvel[6 * body_id + 2];
    result.twist.linear.x = data->cvel[6 * body_id + 3];
    result.twist.linear.y = data->cvel[6 * body_id + 4];
    result.twist.linear.z = data->cvel[6 * body_id + 5];
    result.valid = true;
    return result;
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<interfaces::msg::TrackedRigidBodyArray>::SharedPtr
      bodies_publisher_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr collision_publisher_;
  std::unordered_set<int> robot_bodies_;
  int target_body_{-1};
  int obstacle_body_{-1};
  double publish_rate_{100.0};
  double last_publish_time_{-1.0};
  std::array<double, 3> previous_obstacle_position_{};
  bool have_obstacle_sample_{false};
};
}  // namespace simulation

PLUGINLIB_EXPORT_CLASS(simulation::GroundTruthPlugin,
                       mujoco_ros2_control_plugins::MuJoCoROS2ControlPluginBase)
