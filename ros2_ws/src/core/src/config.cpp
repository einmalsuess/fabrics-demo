#include "core/config.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <set>
#include <sstream>

namespace core {
namespace {

void keys(const YAML::Node &node, const std::string &section,
          std::initializer_list<const char *> expected_values) {
  if (!node.IsMap()) throw ConfigError("section '" + section + "' must be a mapping");
  std::set<std::string> expected;
  for (const char *key : expected_values) expected.emplace(key);
  std::set<std::string> actual;
  for (const auto &item : node) actual.emplace(item.first.as<std::string>());
  if (actual != expected) {
    std::ostringstream error;
    error << "section '" << section << "' keys do not match schema";
    throw ConfigError(error.str());
  }
}

template <int Size>
Eigen::Matrix<double, Size, 1> vector(const YAML::Node &node, const char *name) {
  if (!node.IsSequence() || node.size() != Size)
    throw ConfigError(std::string(name) + " has invalid size");
  Eigen::Matrix<double, Size, 1> value;
  for (int index = 0; index < Size; ++index) value(index) = node[index].as<double>();
  if (!value.array().isFinite().all()) throw ConfigError(std::string(name) + " must be finite");
  return value;
}

motion::JointLimits limits(const YAML::Node &node) {
  if (!node.IsSequence() || node.size() != 7)
    throw ConfigError("joint_soft_limits must have seven rows");
  motion::JointLimits value;
  for (int row = 0; row < 7; ++row)
    value.row(row) = vector<2>(node[row], "joint limit").transpose();
  return value;
}

void positive(double value, const char *name, bool allow_zero = false) {
  if (!std::isfinite(value) || (allow_zero ? value < 0.0 : value <= 0.0))
    throw ConfigError(std::string(name) + " has invalid numeric value");
}

}  // namespace

AppConfig load_config(const std::string &path) {
  try {
    const YAML::Node root = YAML::LoadFile(path);
    keys(root, "root",
         {"scenario", "simulation", "robot", "object", "dynamic_obstacles", "pick", "place",
          "fabrics", "grasp", "safety", "fsm", "evaluation"});
    AppConfig c;
    const auto scenario = root["scenario"];
    keys(scenario, "scenario",
         {"name", "obstacle_input_enabled", "capture_baseline", "visualization"});
    c.scenario.name = scenario["name"].as<std::string>();
    c.scenario.obstacle_input_enabled = scenario["obstacle_input_enabled"].as<bool>();
    c.scenario.capture_baseline = scenario["capture_baseline"].as<bool>();
    const auto visual = scenario["visualization"];
    keys(visual, "scenario.visualization",
         {"show_baseline_path", "show_actual_path", "show_safety_envelope", "show_closest_distance",
          "path_sample_period", "maximum_path_points"});
    c.scenario.visualization = {
        visual["show_baseline_path"].as<bool>(),   visual["show_actual_path"].as<bool>(),
        visual["show_safety_envelope"].as<bool>(), visual["show_closest_distance"].as<bool>(),
        visual["path_sample_period"].as<double>(), visual["maximum_path_points"].as<int>()};

    const auto simulation = root["simulation"];
    keys(simulation, "simulation", {"dt", "planner_dt", "render_fps", "episode_duration"});
    c.simulation = {simulation["dt"].as<double>(), simulation["planner_dt"].as<double>(),
                    simulation["render_fps"].as<int>(),
                    simulation["episode_duration"].as<double>()};
    const auto robot = root["robot"];
    keys(robot, "robot",
         {"initial_q", "joint_soft_limits", "velocity_limits", "acceleration_limits"});
    c.robot = {vector<7>(robot["initial_q"], "initial_q"),
               vector<7>(robot["velocity_limits"], "velocity_limits"),
               vector<7>(robot["acceleration_limits"], "acceleration_limits"),
               limits(robot["joint_soft_limits"])};

    const auto object = root["object"];
    keys(object, "object",
         {"size", "mass", "initial_position", "speed_range", "drive_kp", "drive_kd",
          "max_drive_force", "max_orientation_torque"});
    c.object = {vector<3>(object["size"], "object.size"),
                vector<3>(object["initial_position"], "object.initial_position"),
                object["mass"].as<double>(),
                vector<2>(object["speed_range"], "object.speed_range"),
                object["drive_kp"].as<double>(),
                object["drive_kd"].as<double>(),
                object["max_drive_force"].as<double>(),
                object["max_orientation_torque"].as<double>()};

    const auto obstacles = root["dynamic_obstacles"];
    keys(obstacles, "dynamic_obstacles",
         {"max_count", "radius", "speed_range", "phase_range", "origin_jitter", "trajectory"});
    const auto trajectory = obstacles["trajectory"];
    keys(trajectory, "dynamic_obstacles.trajectory", {"type", "origin", "axis", "amplitude"});
    c.dynamic_obstacles = {
        obstacles["max_count"].as<int>(),
        obstacles["radius"].as<double>(),
        vector<2>(obstacles["speed_range"], "obstacle speed"),
        vector<2>(obstacles["phase_range"], "obstacle phase"),
        vector<3>(obstacles["origin_jitter"], "origin jitter"),
        {trajectory["type"].as<std::string>(), vector<3>(trajectory["origin"], "trajectory origin"),
         vector<3>(trajectory["axis"], "trajectory axis"), trajectory["amplitude"].as<double>()}};
    const double axis_norm = c.dynamic_obstacles.trajectory.axis.norm();
    if (c.dynamic_obstacles.trajectory.type != "harmonic" || axis_norm <= 1e-12)
      throw ConfigError("invalid obstacle trajectory");
    c.dynamic_obstacles.trajectory.axis /= axis_norm;

    const auto pick = root["pick"];
    keys(pick, "pick",
         {"pregrasp_height", "grasp_height", "reach_radius", "intercept_horizon",
          "position_tolerance", "grasp_position_tolerance", "velocity_tolerance", "descent_rate"});
    c.pick = {
        pick["pregrasp_height"].as<double>(),    pick["grasp_height"].as<double>(),
        pick["reach_radius"].as<double>(),       pick["intercept_horizon"].as<double>(),
        pick["position_tolerance"].as<double>(), pick["grasp_position_tolerance"].as<double>(),
        pick["velocity_tolerance"].as<double>(), pick["descent_rate"].as<double>()};
    const auto place = root["place"];
    keys(place, "place",
         {"position", "approach_height", "position_tolerance", "release_position_tolerance",
          "maximum_settling_speed", "settling_duration"});
    c.place = {vector<3>(place["position"], "place position"),
               place["approach_height"].as<double>(),
               place["position_tolerance"].as<double>(),
               place["release_position_tolerance"].as<double>(),
               place["maximum_settling_speed"].as<double>(),
               place["settling_duration"].as<double>()};

    const auto fabrics = root["fabrics"];
    keys(fabrics, "fabrics",
         {"collision_links", "base_link", "end_effector_link", "link_radius", "normal_hand_radius",
          "payload_hand_radius", "dynamic_obstacle_buffer", "table_hand_radius", "velocity_mode",
          "collision_finsler_gain", "damper_beta_gain", "attractor_potential_gain",
          "pregrasp_position_weight"});
    for (const auto &link : fabrics["collision_links"])
      c.fabrics.collision_links.push_back(link.as<std::string>());
    c.fabrics.base_link = fabrics["base_link"].as<std::string>();
    c.fabrics.end_effector_link = fabrics["end_effector_link"].as<std::string>();
    c.fabrics.link_radius = fabrics["link_radius"].as<double>();
    c.fabrics.normal_hand_radius = fabrics["normal_hand_radius"].as<double>();
    c.fabrics.payload_hand_radius = fabrics["payload_hand_radius"].as<double>();
    c.fabrics.dynamic_obstacle_buffer = fabrics["dynamic_obstacle_buffer"].as<double>();
    c.fabrics.table_hand_radius = fabrics["table_hand_radius"].as<double>();
    c.fabrics.velocity_mode = fabrics["velocity_mode"].as<bool>();
    c.fabrics.collision_finsler_gain = fabrics["collision_finsler_gain"].as<double>();
    c.fabrics.damper_beta_gain = fabrics["damper_beta_gain"].as<double>();
    c.fabrics.attractor_potential_gain = fabrics["attractor_potential_gain"].as<double>();
    c.fabrics.pregrasp_position_weight = fabrics["pregrasp_position_weight"].as<double>();

    const auto grasp = root["grasp"];
    keys(grasp, "grasp",
         {"open_width", "closed_width", "close_rate", "open_rate", "contact_dwell_steps",
          "release_dwell_steps", "maximum_relative_speed", "maximum_center_offset",
          "maximum_tool_tilt_degrees", "weld_enabled"});
    c.grasp = {grasp["open_width"].as<double>(),
               grasp["closed_width"].as<double>(),
               grasp["close_rate"].as<double>(),
               grasp["open_rate"].as<double>(),
               grasp["contact_dwell_steps"].as<int>(),
               grasp["release_dwell_steps"].as<int>(),
               grasp["maximum_relative_speed"].as<double>(),
               grasp["maximum_center_offset"].as<double>(),
               grasp["maximum_tool_tilt_degrees"].as<double>(),
               grasp["weld_enabled"].as<bool>()};
    const auto safety = root["safety"];
    keys(safety, "safety",
         {"minimum_clearance", "clearance_stop_margin", "table_clearance_stop", "planner_timeout",
          "global_timeout", "saturation_steps"});
    c.safety = {
        safety["minimum_clearance"].as<double>(),    safety["clearance_stop_margin"].as<double>(),
        safety["table_clearance_stop"].as<double>(), safety["planner_timeout"].as<double>(),
        safety["global_timeout"].as<double>(),       safety["saturation_steps"].as<int>()};
    const auto fsm = root["fsm"];
    keys(fsm, "fsm", {"dwell_steps", "phase_timeout", "grasp_timeout", "max_grasp_retries"});
    c.fsm = {fsm["dwell_steps"].as<int>(), fsm["phase_timeout"].as<double>(),
             fsm["grasp_timeout"].as<double>(), fsm["max_grasp_retries"].as<int>()};
    const auto evaluation = root["evaluation"];
    keys(evaluation, "evaluation",
         {"episode_count", "seed_start", "output_directory", "minimum_success_rate",
          "maximum_place_error", "maximum_planning_p99_ms"});
    c.evaluation = {evaluation["episode_count"].as<int>(),
                    evaluation["seed_start"].as<int>(),
                    evaluation["output_directory"].as<std::string>(),
                    evaluation["minimum_success_rate"].as<double>(),
                    evaluation["maximum_place_error"].as<double>(),
                    evaluation["maximum_planning_p99_ms"].as<double>()};

    positive(c.simulation.dt, "simulation.dt");
    positive(c.simulation.planner_dt, "simulation.planner_dt");
    positive(c.pick.reach_radius, "pick.reach_radius");
    positive(c.pick.descent_rate, "pick.descent_rate");
    positive(c.grasp.open_width, "grasp.open_width");
    positive(c.safety.global_timeout, "safety.global_timeout");
    if ((c.robot.joint_soft_limits.col(0).array() >= c.robot.joint_soft_limits.col(1).array())
            .any() ||
        (c.robot.velocity_limits.array() <= 0).any() ||
        (c.robot.acceleration_limits.array() <= 0).any())
      throw ConfigError("invalid robot limits");
    return c;
  } catch (const ConfigError &) {
    throw;
  } catch (const std::exception &error) {
    throw ConfigError("cannot load configuration: " + std::string(error.what()));
  }
}

}  // namespace core
