#include "simulation/sensor_effects.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <utility>

namespace simulation {
namespace {

void require_nonnegative_finite(double value, const char *name) {
  if (!std::isfinite(value) || value < 0.0) {
    throw std::invalid_argument(std::string(name) + " must be finite and nonnegative");
  }
}

void validate_image(const sensor_msgs::msg::Image &message, const char *encoding,
                    std::size_t bytes_per_pixel) {
  if (message.encoding != encoding) {
    throw std::invalid_argument(std::string("expected image encoding ") + encoding);
  }
  if (message.height == 0 || message.width == 0) {
    throw std::invalid_argument("image dimensions must be nonzero");
  }
  const auto expected_step = static_cast<std::size_t>(message.width) * bytes_per_pixel;
  if (message.step != expected_step) {
    throw std::invalid_argument("image stride does not match tightly packed encoding");
  }
  const auto expected_size = static_cast<std::size_t>(message.height) * message.step;
  if (message.data.size() != expected_size) {
    throw std::invalid_argument("image data size does not match dimensions and stride");
  }
}

}  // namespace

SensorEffects::SensorEffects(const SensorEffectConfig &config)
    : config_(config),
      rgb_rng_(config.seed + 1U),
      depth_rng_(config.seed + 2U),
      joint_rng_(config.seed + 3U),
      latency_rng_(config.seed + 4U),
      wrench_rng_(config.seed + 5U) {
  require_nonnegative_finite(config_.rgb_sigma, "rgb_sigma");
  require_nonnegative_finite(config_.depth_sigma_m, "depth_sigma_m");
  require_nonnegative_finite(config_.joint_position_sigma_rad, "joint_position_sigma_rad");
  require_nonnegative_finite(config_.joint_velocity_sigma_rad_s, "joint_velocity_sigma_rad_s");
  require_nonnegative_finite(config_.wrench_force_sigma_n, "wrench_force_sigma_n");
  require_nonnegative_finite(config_.wrench_torque_sigma_nm, "wrench_torque_sigma_nm");
  require_nonnegative_finite(config_.latency_min_s, "latency_min_s");
  require_nonnegative_finite(config_.latency_max_s, "latency_max_s");
  if (!std::isfinite(config_.depth_dropout_probability) ||
      config_.depth_dropout_probability < 0.0 || config_.depth_dropout_probability > 1.0) {
    throw std::invalid_argument("depth_dropout_probability must be in [0, 1]");
  }
  if (config_.latency_min_s > config_.latency_max_s) {
    throw std::invalid_argument("latency_min_s must not exceed latency_max_s");
  }
}

sensor_msgs::msg::Image SensorEffects::add_rgb_noise(const sensor_msgs::msg::Image &message) {
  validate_image(message, "rgb8", 3U);
  auto result = message;
  cv::Mat pixels(static_cast<int>(result.height), static_cast<int>(result.width), CV_8UC3,
                 result.data.data(), result.step);
  cv::Mat widened;
  pixels.convertTo(widened, CV_16SC3);
  cv::Mat noise(pixels.rows, pixels.cols, CV_16SC3);
  rgb_rng_.fill(noise, cv::RNG::NORMAL, 0.0, config_.rgb_sigma);
  cv::add(widened, noise, widened);
  widened.convertTo(pixels, CV_8UC3);
  return result;
}

sensor_msgs::msg::Image SensorEffects::add_depth_effects(const sensor_msgs::msg::Image &message) {
  validate_image(message, "32FC1", sizeof(float));
  auto result = message;
  std::vector<float> depth(result.data.size() / sizeof(float));
  std::memcpy(depth.data(), result.data.data(), result.data.size());
  cv::Mat noise(static_cast<int>(result.height), static_cast<int>(result.width), CV_32FC1);
  cv::Mat dropout(static_cast<int>(result.height), static_cast<int>(result.width), CV_32FC1);
  depth_rng_.fill(noise, cv::RNG::NORMAL, 0.0, config_.depth_sigma_m);
  depth_rng_.fill(dropout, cv::RNG::UNIFORM, 0.0, 1.0);
  const auto *noise_values = noise.ptr<float>();
  const auto *dropout_values = dropout.ptr<float>();
  for (std::size_t index = 0; index < depth.size(); ++index) {
    auto &value = depth[index];
    const bool valid = std::isfinite(value) && value >= 0.2F && value <= 3.0F;
    if (!valid) {
      value = std::numeric_limits<float>::quiet_NaN();
    } else {
      value += noise_values[index];
    }
    if (dropout_values[index] < config_.depth_dropout_probability) {
      value = std::numeric_limits<float>::quiet_NaN();
    }
  }
  std::memcpy(result.data.data(), depth.data(), result.data.size());
  return result;
}

sensor_msgs::msg::JointState SensorEffects::add_joint_noise(
    const sensor_msgs::msg::JointState &message) {
  auto result = message;
  std::normal_distribution<double> position_noise(0.0, config_.joint_position_sigma_rad);
  std::normal_distribution<double> velocity_noise(0.0, config_.joint_velocity_sigma_rad_s);
  for (auto &position : result.position) {
    position += position_noise(joint_rng_);
  }
  for (auto &velocity : result.velocity) {
    velocity += velocity_noise(joint_rng_);
  }
  return result;
}

geometry_msgs::msg::WrenchStamped SensorEffects::add_wrench_noise(
    const geometry_msgs::msg::WrenchStamped &message) {
  auto result = message;
  std::normal_distribution<double> force_noise(0.0, config_.wrench_force_sigma_n);
  std::normal_distribution<double> torque_noise(0.0, config_.wrench_torque_sigma_nm);
  result.wrench.force.x += force_noise(wrench_rng_);
  result.wrench.force.y += force_noise(wrench_rng_);
  result.wrench.force.z += force_noise(wrench_rng_);
  result.wrench.torque.x += torque_noise(wrench_rng_);
  result.wrench.torque.y += torque_noise(wrench_rng_);
  result.wrench.torque.z += torque_noise(wrench_rng_);
  return result;
}

double SensorEffects::next_latency_seconds() {
  std::lock_guard<std::mutex> lock(latency_mutex_);
  std::uniform_real_distribution<double> latency(config_.latency_min_s, config_.latency_max_s);
  return latency(latency_rng_);
}

DelayedPublisherQueue::DelayedPublisherQueue(std::size_t capacity) : capacity_(capacity) {
  if (capacity_ == 0) {
    throw std::invalid_argument("delayed publisher queue capacity must be positive");
  }
}

bool DelayedPublisherQueue::Later::operator()(const Item &left, const Item &right) const {
  if (left.due_nanoseconds != right.due_nanoseconds) {
    return left.due_nanoseconds > right.due_nanoseconds;
  }
  return left.sequence > right.sequence;
}

void DelayedPublisherQueue::schedule(std::int64_t due_nanoseconds, std::function<void()> callback) {
  if (!callback) {
    throw std::invalid_argument("delayed publisher callback must be valid");
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (pending_.size() >= capacity_) {
    throw std::overflow_error("delayed publisher queue capacity exceeded");
  }
  pending_.push(Item{due_nanoseconds, next_sequence_++, std::move(callback)});
}

std::size_t DelayedPublisherQueue::publish_due(std::int64_t now_nanoseconds) {
  std::size_t published = 0;
  while (true) {
    std::function<void()> callback;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (pending_.empty() || pending_.top().due_nanoseconds > now_nanoseconds) {
        break;
      }
      callback = pending_.top().callback;
      pending_.pop();
    }
    callback();
    ++published;
  }
  return published;
}

std::size_t DelayedPublisherQueue::size() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return pending_.size();
}

}  // namespace simulation
