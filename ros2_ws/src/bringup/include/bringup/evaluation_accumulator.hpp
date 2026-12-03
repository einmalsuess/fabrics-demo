#pragma once

#include <control_msgs/msg/joint_trajectory_controller_state.hpp>
#include <cstddef>
#include <deque>
#include <interfaces/msg/tracked_rigid_body_array.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <map>
#include <optional>
#include <sensor_msgs/msg/joint_state.hpp>
#include <string>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <vector>

namespace bringup {

struct EvaluationSummary {
  std::size_t matched_samples{}, unmatched_samples{}, forbidden_collision_count{};
  std::optional<double> object_position_rmse, obstacle_position_rmse, obstacle_velocity_rmse,
      target_velocity_rmse, perception_latency_p95;
  std::vector<std::string> phase_sequence, safety_status_sequence;
  double maximum_wrench_newtons{};
  std::optional<std::vector<double>> last_arm_command, last_joint_position,
      last_controller_reference;
  std::optional<double> last_command_reference_error, maximum_command_reference_error,
      minimum_estimated_clearance, final_place_error;
  std::size_t matched_arm_commands{}, unmatched_arm_commands{};
  bool success{};
  std::string final_command_hash;
};

class EvaluationAccumulator {
 public:
  explicit EvaluationAccumulator(double match_tolerance = 0.01,
                                 double command_match_tolerance = 0.05);
  void add_truth(const interfaces::msg::TrackedRigidBodyArray &message);
  void add_estimates(const interfaces::msg::TrackedRigidBodyArray &message);
  void add_collision(bool active);
  void add_phase(const std::string &phase);
  void add_safety(const std::string &status);
  void add_wrench(const geometry_msgs::msg::WrenchStamped &message);
  void add_command(const trajectory_msgs::msg::JointTrajectory &message);
  void add_joint_state(const sensor_msgs::msg::JointState &message);
  void add_controller_state(const control_msgs::msg::JointTrajectoryControllerState &message);
  void add_clearance(double clearance);

  [[nodiscard]] EvaluationSummary summary() const;
  [[nodiscard]] std::string summary_json() const;
  [[nodiscard]] std::size_t row_count() const noexcept;
  [[nodiscard]] std::vector<std::string> rows_json_from(std::size_t index) const;
  [[nodiscard]] std::vector<std::string> missing_topics() const;

 private:
  struct Row {
    std::string object_id;
    double source_time{}, estimate_time{}, arrival_time{};
    bool valid{};
    std::vector<double> estimate_position, truth_position, estimate_velocity, truth_velocity;
    double position_error{}, velocity_error{}, latency{};
  };
  double match_tolerance_, command_match_tolerance_;
  std::map<std::string, std::deque<interfaces::msg::TrackedRigidBody>> truth_;
  std::vector<Row> rows_;
  std::map<std::string, double> last_source_time_;
  std::size_t unmatched_{}, collision_events_{}, matched_arm_commands_{};
  bool collision_active_{};
  std::vector<std::string> phases_, safety_statuses_;
  double maximum_wrench_newtons_{}, maximum_command_reference_error_{};
  std::optional<std::vector<double>> last_arm_command_, last_joint_position_,
      last_controller_reference_;
  std::deque<std::vector<double>> pending_arm_commands_;
  std::optional<double> minimum_estimated_clearance_;
  std::vector<unsigned char> command_bytes_;
  std::map<std::string, bool> seen_;
};

}  // namespace bringup
