#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <mutex>
#include <opencv2/core.hpp>
#include <queue>
#include <random>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <vector>

namespace simulation {

struct SensorEffectConfig {
  std::uint64_t seed{20260907};
  double rgb_sigma{2.0};
  double depth_sigma_m{0.005};
  double depth_dropout_probability{0.01};
  double joint_position_sigma_rad{0.0001};
  double joint_velocity_sigma_rad_s{0.001};
  double wrench_force_sigma_n{0.15};
  double wrench_torque_sigma_nm{0.01};
  double latency_min_s{0.02};
  double latency_max_s{0.04};
};

class SensorEffects {
 public:
  explicit SensorEffects(const SensorEffectConfig &config);

  sensor_msgs::msg::Image add_rgb_noise(const sensor_msgs::msg::Image &message);
  sensor_msgs::msg::Image add_depth_effects(const sensor_msgs::msg::Image &message);
  sensor_msgs::msg::JointState add_joint_noise(const sensor_msgs::msg::JointState &message);
  geometry_msgs::msg::WrenchStamped add_wrench_noise(
      const geometry_msgs::msg::WrenchStamped &message);
  double next_latency_seconds();

 private:
  SensorEffectConfig config_;
  cv::RNG rgb_rng_;
  cv::RNG depth_rng_;
  std::mt19937_64 joint_rng_;
  std::mt19937_64 latency_rng_;
  std::mt19937_64 wrench_rng_;
  std::mutex latency_mutex_;
};

class DelayedPublisherQueue {
 public:
  explicit DelayedPublisherQueue(std::size_t capacity);
  void schedule(std::int64_t due_nanoseconds, std::function<void()> callback);
  std::size_t publish_due(std::int64_t now_nanoseconds);
  std::size_t size() const;

 private:
  struct Item {
    std::int64_t due_nanoseconds;
    std::uint64_t sequence;
    std::function<void()> callback;
  };
  struct Later {
    bool operator()(const Item &left, const Item &right) const;
  };

  std::size_t capacity_;
  std::uint64_t next_sequence_{0};
  mutable std::mutex mutex_;
  std::priority_queue<Item, std::vector<Item>, Later> pending_;
};

}  // namespace simulation
