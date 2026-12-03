#include <control_msgs/msg/joint_trajectory_controller_state.hpp>
#include <interfaces/msg/tracked_rigid_body_array.hpp>
#include <filesystem>
#include <fstream>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/string.hpp>
#include <string>
#include <trajectory_msgs/msg/joint_trajectory.hpp>

#include "bringup/evaluation_accumulator.hpp"

namespace bringup {

class EvaluatorNode final : public rclcpp::Node {
 public:
  EvaluatorNode() : Node("evaluator") {
    const auto directory = std::filesystem::path(
        declare_parameter<std::string>("output_directory", "/workspace/artifacts/phase3"));
    const auto run_id = declare_parameter<std::string>("run_id", "latest");
    if (run_id.empty()) throw std::invalid_argument("run_id must be nonempty");
    std::filesystem::create_directories(directory);
    events_path_ = directory / (run_id + ".jsonl");
    summary_path_ = directory / (run_id + ".json");
    std::ofstream(events_path_, std::ios::trunc);
    const auto sensor_qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort();
    truth_subscription_ =
        create_subscription<interfaces::msg::TrackedRigidBodyArray>(
            "/sim/ground_truth/bodies", 10,
            [this](const interfaces::msg::TrackedRigidBodyArray &message) {
              accumulator_.add_truth(message);
            });
    collision_subscription_ = create_subscription<std_msgs::msg::Bool>(
        "/sim/ground_truth/forbidden_collision", 10,
        [this](const std_msgs::msg::Bool &message) { accumulator_.add_collision(message.data); });
    estimate_subscription_ =
        create_subscription<interfaces::msg::TrackedRigidBodyArray>(
            "/tracked_bodies", sensor_qos,
            [this](const interfaces::msg::TrackedRigidBodyArray &message) {
              const auto before = accumulator_.row_count();
              accumulator_.add_estimates(message);
              std::ofstream stream(events_path_, std::ios::app);
              for (const auto &row : accumulator_.rows_json_from(before)) stream << row << '\n';
            });
    phase_subscription_ = create_subscription<std_msgs::msg::String>(
        "/pick_place/phase", 5,
        [this](const std_msgs::msg::String &message) { accumulator_.add_phase(message.data); });
    safety_subscription_ = create_subscription<std_msgs::msg::String>(
        "/pick_place/safety_status", 5,
        [this](const std_msgs::msg::String &message) { accumulator_.add_safety(message.data); });
    wrench_subscription_ = create_subscription<geometry_msgs::msg::WrenchStamped>(
        "/wrist/force_torque", sensor_qos,
        [this](const geometry_msgs::msg::WrenchStamped &message) {
          accumulator_.add_wrench(message);
        });
    joint_subscription_ = create_subscription<sensor_msgs::msg::JointState>(
        "/joint_states", sensor_qos, [this](const sensor_msgs::msg::JointState &message) {
          accumulator_.add_joint_state(message);
        });
    command_subscription_ = create_subscription<trajectory_msgs::msg::JointTrajectory>(
        "/arm_controller/joint_trajectory", 10,
        [this](const trajectory_msgs::msg::JointTrajectory &message) {
          accumulator_.add_command(message);
        });
    controller_subscription_ =
        create_subscription<control_msgs::msg::JointTrajectoryControllerState>(
            "/arm_controller/controller_state", sensor_qos,
            [this](const control_msgs::msg::JointTrajectoryControllerState &message) {
              accumulator_.add_controller_state(message);
            });
    clearance_subscription_ = create_subscription<std_msgs::msg::Float64>(
        "/pick_place/minimum_clearance", sensor_qos, [this](const std_msgs::msg::Float64 &message) {
          accumulator_.add_clearance(message.data);
        });
    status_publisher_ = create_publisher<std_msgs::msg::String>("/phase2/evaluation", 1);
    flush_timer_ = create_wall_timer(std::chrono::seconds(1), [this] { flush(true); });
  }

  ~EvaluatorNode() override {
    try {
      flush(false);
    } catch (...) {
    }
  }

 private:
  void flush(bool publish) {
    const auto json = accumulator_.summary_json();
    const auto missing = accumulator_.missing_topics();
    if (publish && !missing.empty()) {
      std::string topics;
      for (const auto &topic : missing) topics += (topics.empty() ? "" : ",") + topic;
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "evaluation is waiting for topics: %s",
                           topics.c_str());
    }
    auto temporary = summary_path_;
    temporary += ".tmp";
    {
      std::ofstream stream(temporary, std::ios::trunc);
      if (!stream) throw std::runtime_error("cannot write evaluation summary");
      stream << json << '\n';
    }
    std::filesystem::rename(temporary, summary_path_);
    if (publish && rclcpp::ok()) {
      std_msgs::msg::String message;
      message.data = json;
      status_publisher_->publish(message);
    }
  }

  EvaluationAccumulator accumulator_;
  std::filesystem::path events_path_, summary_path_;
  rclcpp::Subscription<interfaces::msg::TrackedRigidBodyArray>::SharedPtr
      truth_subscription_,
      estimate_subscription_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr collision_subscription_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr phase_subscription_, safety_subscription_;
  rclcpp::Subscription<geometry_msgs::msg::WrenchStamped>::SharedPtr wrench_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_subscription_;
  rclcpp::Subscription<trajectory_msgs::msg::JointTrajectory>::SharedPtr command_subscription_;
  rclcpp::Subscription<control_msgs::msg::JointTrajectoryControllerState>::SharedPtr
      controller_subscription_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr clearance_subscription_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_publisher_;
  rclcpp::TimerBase::SharedPtr flush_timer_;
};

}  // namespace bringup

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<bringup::EvaluatorNode>());
  } catch (const std::exception &error) {
    RCLCPP_FATAL(rclcpp::get_logger("evaluator"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
