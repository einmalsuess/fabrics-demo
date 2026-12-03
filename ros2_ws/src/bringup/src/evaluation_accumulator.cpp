#include "bringup/evaluation_accumulator.hpp"

#include <openssl/sha.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <iomanip>
#include <limits>
#include <set>
#include <sstream>
#include <stdexcept>

namespace bringup {
namespace {

double seconds(const builtin_interfaces::msg::Time &stamp) {
  return stamp.sec + stamp.nanosec * 1e-9;
}

std::array<double, 3> position(const interfaces::msg::TrackedRigidBody &body) {
  return {body.pose.position.x, body.pose.position.y, body.pose.position.z};
}

std::array<double, 3> velocity(const interfaces::msg::TrackedRigidBody &body) {
  return {body.twist.linear.x, body.twist.linear.y, body.twist.linear.z};
}

double error(const std::array<double, 3> &left, const std::array<double, 3> &right) {
  return std::hypot(left[0] - right[0], left[1] - right[1], left[2] - right[2]);
}

std::optional<double> rmse(const std::vector<double> &values) {
  if (values.empty()) return std::nullopt;
  double squares = 0.;
  for (double value : values) squares += value * value;
  return std::sqrt(squares / static_cast<double>(values.size()));
}

std::optional<double> percentile95(std::vector<double> values) {
  if (values.empty()) return std::nullopt;
  std::sort(values.begin(), values.end());
  const double position = .95 * static_cast<double>(values.size() - 1);
  const auto lower = static_cast<std::size_t>(std::floor(position));
  const auto upper = static_cast<std::size_t>(std::ceil(position));
  const double fraction = position - static_cast<double>(lower);
  return values[lower] * (1. - fraction) + values[upper] * fraction;
}

std::string escape(const std::string &value) {
  std::ostringstream stream;
  for (char character : value) {
    if (character == '"' || character == '\\') stream << '\\';
    if (character == '\n')
      stream << "\\n";
    else
      stream << character;
  }
  return stream.str();
}

void optional_number(std::ostringstream &stream, const std::optional<double> &value) {
  if (value)
    stream << *value;
  else
    stream << "null";
}

void string_array(std::ostringstream &stream, const std::vector<std::string> &values) {
  stream << '[';
  for (std::size_t i = 0; i < values.size(); ++i) {
    if (i) stream << ',';
    stream << '"' << escape(values[i]) << '"';
  }
  stream << ']';
}

void number_array(std::ostringstream &stream, const std::optional<std::vector<double>> &values) {
  if (!values) {
    stream << "null";
    return;
  }
  stream << '[';
  for (std::size_t i = 0; i < values->size(); ++i) {
    if (i) stream << ',';
    stream << (*values)[i];
  }
  stream << ']';
}

std::string digest(const std::vector<unsigned char> &bytes) {
  std::array<unsigned char, SHA256_DIGEST_LENGTH> output{};
  SHA256(bytes.data(), bytes.size(), output.data());
  std::ostringstream stream;
  stream << std::hex << std::setfill('0');
  for (unsigned char value : output) stream << std::setw(2) << static_cast<int>(value);
  return stream.str();
}

}  // namespace

EvaluationAccumulator::EvaluationAccumulator(double match_tolerance, double command_match_tolerance)
    : match_tolerance_(match_tolerance), command_match_tolerance_(command_match_tolerance) {
  if (!std::isfinite(match_tolerance_) || match_tolerance_ < 0. ||
      !std::isfinite(command_match_tolerance_) || command_match_tolerance_ < 0.) {
    throw std::invalid_argument("evaluation tolerances must be finite and nonnegative");
  }
  for (const auto &topic :
       {"/sim/ground_truth/bodies", "/tracked_bodies", "/sim/ground_truth/forbidden_collision",
        "/pick_place/phase", "/pick_place/safety_status", "/wrist/force_torque", "/joint_states",
        "/arm_controller/joint_trajectory", "/arm_controller/controller_state",
        "/pick_place/minimum_clearance"}) {
    seen_[topic] = false;
  }
}

void EvaluationAccumulator::add_truth(
    const interfaces::msg::TrackedRigidBodyArray &message) {
  seen_["/sim/ground_truth/bodies"] = true;
  for (const auto &body : message.bodies) {
    auto &queue = truth_[body.object_id];
    queue.push_back(body);
    if (queue.size() > 400) queue.pop_front();
  }
}

void EvaluationAccumulator::add_estimates(
    const interfaces::msg::TrackedRigidBodyArray &message) {
  seen_["/tracked_bodies"] = true;
  const double arrival = seconds(message.header.stamp);
  for (const auto &estimate : message.bodies) {
    const double source = seconds(estimate.source_stamp);
    const auto last = last_source_time_.find(estimate.object_id);
    if (last != last_source_time_.end() && source <= last->second) continue;
    const auto candidates = truth_.find(estimate.object_id);
    if (candidates == truth_.end() || candidates->second.empty()) {
      ++unmatched_;
      continue;
    }
    const auto truth = std::min_element(candidates->second.begin(), candidates->second.end(),
                                        [source](const auto &left, const auto &right) {
                                          return std::abs(seconds(left.header.stamp) - source) <
                                                 std::abs(seconds(right.header.stamp) - source);
                                        });
    if (std::abs(seconds(truth->header.stamp) - source) > match_tolerance_) {
      ++unmatched_;
      continue;
    }
    last_source_time_[estimate.object_id] = source;
    const auto estimate_position = position(estimate);
    const auto truth_position = position(*truth);
    const auto estimate_velocity = velocity(estimate);
    const auto truth_velocity = velocity(*truth);
    rows_.push_back({estimate.object_id,
                     source,
                     seconds(estimate.header.stamp),
                     arrival,
                     estimate.valid,
                     {estimate_position.begin(), estimate_position.end()},
                     {truth_position.begin(), truth_position.end()},
                     {estimate_velocity.begin(), estimate_velocity.end()},
                     {truth_velocity.begin(), truth_velocity.end()},
                     error(estimate_position, truth_position),
                     error(estimate_velocity, truth_velocity),
                     std::max(0., arrival - source)});
  }
}

void EvaluationAccumulator::add_collision(bool active) {
  seen_["/sim/ground_truth/forbidden_collision"] = true;
  if (active && !collision_active_) ++collision_events_;
  collision_active_ = active;
}

void EvaluationAccumulator::add_phase(const std::string &phase) {
  seen_["/pick_place/phase"] = true;
  if (phases_.empty() || phases_.back() != phase) phases_.push_back(phase);
}

void EvaluationAccumulator::add_safety(const std::string &status) {
  seen_["/pick_place/safety_status"] = true;
  if (safety_statuses_.empty() || safety_statuses_.back() != status) {
    safety_statuses_.push_back(status);
  }
}

void EvaluationAccumulator::add_wrench(const geometry_msgs::msg::WrenchStamped &message) {
  seen_["/wrist/force_torque"] = true;
  const auto &force = message.wrench.force;
  maximum_wrench_newtons_ =
      std::max(maximum_wrench_newtons_, std::hypot(force.x, force.y, force.z));
}

void EvaluationAccumulator::add_command(const trajectory_msgs::msg::JointTrajectory &message) {
  seen_["/arm_controller/joint_trajectory"] = true;
  if (message.points.empty()) return;
  std::vector<double> values = message.points.back().positions;
  for (double &value : values) {
    value = std::round(value * 1e9) / 1e9;
    const auto *begin = reinterpret_cast<const unsigned char *>(&value);
    command_bytes_.insert(command_bytes_.end(), begin, begin + sizeof(value));
  }
  last_arm_command_ = values;
  pending_arm_commands_.push_back(std::move(values));
}

void EvaluationAccumulator::add_joint_state(const sensor_msgs::msg::JointState &message) {
  seen_["/joint_states"] = true;
  if (message.position.size() != message.name.size()) return;
  std::vector<double> result;
  for (int joint = 1; joint <= 7; ++joint) {
    const auto name = "panda_joint" + std::to_string(joint);
    const auto found = std::find(message.name.begin(), message.name.end(), name);
    if (found == message.name.end()) return;
    result.push_back(message.position[static_cast<std::size_t>(found - message.name.begin())]);
  }
  last_joint_position_ = std::move(result);
}

void EvaluationAccumulator::add_controller_state(
    const control_msgs::msg::JointTrajectoryControllerState &message) {
  seen_["/arm_controller/controller_state"] = true;
  if (message.reference.positions.size() != 7) return;
  last_controller_reference_ = message.reference.positions;
  if (pending_arm_commands_.empty()) return;
  double maximum_error = 0.;
  for (std::size_t i = 0; i < 7; ++i) {
    maximum_error = std::max(
        maximum_error, std::abs(pending_arm_commands_.front()[i] - message.reference.positions[i]));
  }
  if (maximum_error <= command_match_tolerance_) {
    pending_arm_commands_.pop_front();
    ++matched_arm_commands_;
    maximum_command_reference_error_ = std::max(maximum_command_reference_error_, maximum_error);
  }
}

void EvaluationAccumulator::add_clearance(double clearance) {
  seen_["/pick_place/minimum_clearance"] = true;
  if (std::isfinite(clearance)) {
    minimum_estimated_clearance_ = minimum_estimated_clearance_
                                       ? std::min(*minimum_estimated_clearance_, clearance)
                                       : clearance;
  }
}

EvaluationSummary EvaluationAccumulator::summary() const {
  std::vector<double> object_position, obstacle_position, obstacle_velocity, target_velocity,
      latency;
  for (const auto &row : rows_) {
    if (row.object_id == "target_object") {
      object_position.push_back(row.position_error);
      target_velocity.push_back(row.velocity_error);
    } else if (row.object_id == "dynamic_obstacle") {
      obstacle_position.push_back(row.position_error);
      obstacle_velocity.push_back(row.velocity_error);
    }
    latency.push_back(row.latency);
  }
  EvaluationSummary result;
  result.matched_samples = rows_.size();
  result.unmatched_samples = unmatched_;
  result.object_position_rmse = rmse(object_position);
  result.obstacle_position_rmse = rmse(obstacle_position);
  result.obstacle_velocity_rmse = rmse(obstacle_velocity);
  result.target_velocity_rmse = rmse(target_velocity);
  result.perception_latency_p95 = percentile95(latency);
  result.forbidden_collision_count = collision_events_;
  result.phase_sequence = phases_;
  result.safety_status_sequence = safety_statuses_;
  result.maximum_wrench_newtons = maximum_wrench_newtons_;
  result.last_arm_command = last_arm_command_;
  result.last_joint_position = last_joint_position_;
  result.last_controller_reference = last_controller_reference_;
  if (last_arm_command_ && last_controller_reference_) {
    double maximum = 0.;
    for (std::size_t i = 0;
         i < std::min(last_arm_command_->size(), last_controller_reference_->size()); ++i) {
      maximum =
          std::max(maximum, std::abs((*last_arm_command_)[i] - (*last_controller_reference_)[i]));
    }
    result.last_command_reference_error = maximum;
  }
  result.matched_arm_commands = matched_arm_commands_;
  result.unmatched_arm_commands = pending_arm_commands_.size();
  if (matched_arm_commands_ != 0) {
    result.maximum_command_reference_error = maximum_command_reference_error_;
  }
  result.minimum_estimated_clearance = minimum_estimated_clearance_;
  const auto target = truth_.find("target_object");
  result.success = !phases_.empty() && phases_.back() == "SUCCESS";
  if (result.success && target != truth_.end() && !target->second.empty()) {
    const auto final = position(target->second.back());
    result.final_place_error = error(final, {.45, .25, .02});
  }
  result.final_command_hash = digest(command_bytes_);
  return result;
}

std::string EvaluationAccumulator::summary_json() const {
  const auto value = summary();
  std::ostringstream stream;
  stream << std::setprecision(17) << '{';
  stream << "\"matched_samples\":" << value.matched_samples;
  stream << ",\"unmatched_samples\":" << value.unmatched_samples;
  stream << ",\"object_position_rmse\":";
  optional_number(stream, value.object_position_rmse);
  stream << ",\"obstacle_position_rmse\":";
  optional_number(stream, value.obstacle_position_rmse);
  stream << ",\"obstacle_velocity_rmse\":";
  optional_number(stream, value.obstacle_velocity_rmse);
  stream << ",\"target_velocity_rmse\":";
  optional_number(stream, value.target_velocity_rmse);
  stream << ",\"perception_latency_p95\":";
  optional_number(stream, value.perception_latency_p95);
  stream << ",\"forbidden_collision_count\":" << value.forbidden_collision_count;
  stream << ",\"phase_sequence\":";
  string_array(stream, value.phase_sequence);
  stream << ",\"missing_topics\":";
  string_array(stream, missing_topics());
  stream << ",\"safety_status_sequence\":";
  string_array(stream, value.safety_status_sequence);
  stream << ",\"maximum_wrench_newtons\":" << value.maximum_wrench_newtons;
  stream << ",\"last_arm_command\":";
  number_array(stream, value.last_arm_command);
  stream << ",\"last_joint_position\":";
  number_array(stream, value.last_joint_position);
  stream << ",\"last_controller_reference\":";
  number_array(stream, value.last_controller_reference);
  stream << ",\"last_command_reference_error\":";
  optional_number(stream, value.last_command_reference_error);
  stream << ",\"matched_arm_commands\":" << value.matched_arm_commands;
  stream << ",\"unmatched_arm_commands\":" << value.unmatched_arm_commands;
  stream << ",\"maximum_command_reference_error\":";
  optional_number(stream, value.maximum_command_reference_error);
  stream << ",\"minimum_estimated_clearance\":";
  optional_number(stream, value.minimum_estimated_clearance);
  stream << ",\"final_place_error\":";
  optional_number(stream, value.final_place_error);
  stream << ",\"success\":" << (value.success ? "true" : "false");
  stream << ",\"final_command_hash\":\"" << value.final_command_hash << "\"}";
  return stream.str();
}

std::size_t EvaluationAccumulator::row_count() const noexcept { return rows_.size(); }

std::vector<std::string> EvaluationAccumulator::rows_json_from(std::size_t index) const {
  std::vector<std::string> result;
  for (; index < rows_.size(); ++index) {
    const auto &row = rows_[index];
    const auto write_vector = [](std::ostringstream &target, const std::vector<double> &values) {
      target << '[';
      for (std::size_t value_index = 0; value_index < values.size(); ++value_index) {
        if (value_index) target << ',';
        target << values[value_index];
      }
      target << ']';
    };
    std::ostringstream stream;
    stream << std::setprecision(17) << "{\"object_id\":\"" << escape(row.object_id)
           << "\",\"source_time\":" << row.source_time << ",\"estimate_time\":" << row.estimate_time
           << ",\"arrival_time\":" << row.arrival_time
           << ",\"valid\":" << (row.valid ? "true" : "false") << ",\"estimate_position\":";
    write_vector(stream, row.estimate_position);
    stream << ",\"truth_position\":";
    write_vector(stream, row.truth_position);
    stream << ",\"estimate_velocity\":";
    write_vector(stream, row.estimate_velocity);
    stream << ",\"truth_velocity\":";
    write_vector(stream, row.truth_velocity);
    stream << ",\"position_error\":" << row.position_error
           << ",\"velocity_error\":" << row.velocity_error << ",\"latency\":" << row.latency << '}';
    result.push_back(stream.str());
  }
  return result;
}

std::vector<std::string> EvaluationAccumulator::missing_topics() const {
  std::vector<std::string> result;
  for (const auto &[topic, seen] : seen_)
    if (!seen) result.push_back(topic);
  return result;
}

}  // namespace bringup
