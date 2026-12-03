#pragma once

#include <Eigen/Core>
#include <stdexcept>
#include <string>
#include <vector>

#include "motion/types.hpp"

namespace core {

class ConfigError : public std::runtime_error {
  using std::runtime_error::runtime_error;
};
class StateError : public std::runtime_error {
  using std::runtime_error::runtime_error;
};

struct VisualizationConfig {
  bool show_baseline_path{}, show_actual_path{}, show_safety_envelope{}, show_closest_distance{};
  double path_sample_period{};
  int maximum_path_points{};
};
struct ScenarioConfig {
  std::string name;
  bool obstacle_input_enabled{}, capture_baseline{};
  VisualizationConfig visualization;
};
struct SimulationConfig {
  double dt{}, planner_dt{};
  int render_fps{};
  double episode_duration{};
};
struct RobotConfig {
  motion::JointVector initial_q, velocity_limits, acceleration_limits;
  motion::JointLimits joint_soft_limits;
};
struct ObjectConfig {
  Eigen::Vector3d size, initial_position;
  double mass{};
  Eigen::Vector2d speed_range;
  double drive_kp{}, drive_kd{}, max_drive_force{}, max_orientation_torque{};
};
struct ObstacleTrajectoryConfig {
  std::string type;
  Eigen::Vector3d origin, axis;
  double amplitude{};
};
struct DynamicObstaclesConfig {
  int max_count{};
  double radius{};
  Eigen::Vector2d speed_range, phase_range;
  Eigen::Vector3d origin_jitter;
  ObstacleTrajectoryConfig trajectory;
};
struct PickConfig {
  double pregrasp_height{}, grasp_height{}, reach_radius{}, intercept_horizon{},
      position_tolerance{}, grasp_position_tolerance{}, velocity_tolerance{}, descent_rate{};
};
struct PlaceConfig {
  Eigen::Vector3d position;
  double approach_height{}, position_tolerance{}, release_position_tolerance{},
      maximum_settling_speed{}, settling_duration{};
};
struct FabricsConfig {
  std::vector<std::string> collision_links;
  std::string base_link, end_effector_link;
  double link_radius{}, normal_hand_radius{}, payload_hand_radius{}, dynamic_obstacle_buffer{},
      table_hand_radius{};
  bool velocity_mode{};
  double collision_finsler_gain{}, damper_beta_gain{}, attractor_potential_gain{},
      pregrasp_position_weight{};
};
struct GraspConfig {
  double open_width{}, closed_width{}, close_rate{}, open_rate{};
  int contact_dwell_steps{}, release_dwell_steps{};
  double maximum_relative_speed{}, maximum_center_offset{}, maximum_tool_tilt_degrees{};
  bool weld_enabled{};
};
struct SafetyConfig {
  double minimum_clearance{}, clearance_stop_margin{}, table_clearance_stop{}, planner_timeout{},
      global_timeout{};
  int saturation_steps{};
};
struct FsmConfig {
  int dwell_steps{};
  double phase_timeout{}, grasp_timeout{};
  int max_grasp_retries{};
};
struct EvaluationConfig {
  int episode_count{}, seed_start{};
  std::string output_directory;
  double minimum_success_rate{}, maximum_place_error{}, maximum_planning_p99_ms{};
};
struct AppConfig {
  ScenarioConfig scenario;
  SimulationConfig simulation;
  RobotConfig robot;
  ObjectConfig object;
  DynamicObstaclesConfig dynamic_obstacles;
  PickConfig pick;
  PlaceConfig place;
  FabricsConfig fabrics;
  GraspConfig grasp;
  SafetyConfig safety;
  FsmConfig fsm;
  EvaluationConfig evaluation;
};

[[nodiscard]] AppConfig load_config(const std::string &path);

}  // namespace core
