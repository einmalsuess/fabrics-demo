#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <vector>

#include "simulation/sensor_effects.hpp"

using simulation::DelayedPublisherQueue;
using simulation::SensorEffectConfig;
using simulation::SensorEffects;

namespace {

SensorEffectConfig config() {
  SensorEffectConfig result;
  result.seed = 20260907;
  result.rgb_sigma = 2.0;
  result.depth_sigma_m = 0.005;
  result.depth_dropout_probability = 0.0;
  result.joint_position_sigma_rad = 0.0001;
  result.joint_velocity_sigma_rad_s = 0.001;
  result.wrench_force_sigma_n = 0.15;
  result.wrench_torque_sigma_nm = 0.01;
  result.latency_min_s = 0.02;
  result.latency_max_s = 0.04;
  return result;
}

sensor_msgs::msg::Image rgb_image() {
  sensor_msgs::msg::Image message;
  message.header.stamp.sec = 17;
  message.header.stamp.nanosec = 31;
  message.height = 1;
  message.width = 2;
  message.encoding = "rgb8";
  message.step = 6;
  message.data = {0, 10, 100, 200, 250, 255};
  return message;
}

sensor_msgs::msg::Image depth_image(const std::vector<float> &values) {
  sensor_msgs::msg::Image message;
  message.header.stamp.sec = 19;
  message.header.stamp.nanosec = 37;
  message.height = 1;
  message.width = static_cast<std::uint32_t>(values.size());
  message.encoding = "32FC1";
  message.step = static_cast<std::uint32_t>(values.size() * sizeof(float));
  message.data.resize(values.size() * sizeof(float));
  std::memcpy(message.data.data(), values.data(), message.data.size());
  return message;
}

std::vector<float> depth_values(const sensor_msgs::msg::Image &message) {
  std::vector<float> result(message.data.size() / sizeof(float));
  std::memcpy(result.data(), message.data.data(), message.data.size());
  return result;
}

}  // namespace

TEST(SensorEffects, FixedSeedIsByteExactAndPreservesStamp) {
  SensorEffects first(config());
  SensorEffects second(config());
  const auto input = rgb_image();
  const auto one = first.add_rgb_noise(input);
  const auto two = second.add_rgb_noise(input);
  EXPECT_EQ(one.data, two.data);
  EXPECT_NE(one.data, input.data);
  EXPECT_EQ(one.header.stamp.sec, input.header.stamp.sec);
  EXPECT_EQ(one.header.stamp.nanosec, input.header.stamp.nanosec);
}

TEST(SensorEffects, DepthNormalizesRangeAddsNoiseAndCanDropOut) {
  SensorEffects effects(config());
  const auto input =
      depth_image({0.19F, 0.2F, 1.0F, 3.0F, 3.01F, std::numeric_limits<float>::infinity()});
  const auto values = depth_values(effects.add_depth_effects(input));
  EXPECT_TRUE(std::isnan(values[0]));
  EXPECT_NEAR(values[1], 0.2, 0.03);
  EXPECT_NEAR(values[2], 1.0, 0.03);
  EXPECT_NEAR(values[3], 3.0, 0.03);
  EXPECT_TRUE(std::isnan(values[4]));
  EXPECT_TRUE(std::isnan(values[5]));

  auto dropout_config = config();
  dropout_config.depth_dropout_probability = 1.0;
  SensorEffects dropout(dropout_config);
  for (const float value : depth_values(dropout.add_depth_effects(depth_image({1.0F, 2.0F})))) {
    EXPECT_TRUE(std::isnan(value));
  }
}

TEST(SensorEffects, JointAndWrenchNoiseAreDeterministic) {
  sensor_msgs::msg::JointState joints;
  joints.header.stamp.sec = 23;
  joints.position = {0.1, 0.2};
  joints.velocity = {0.3, 0.4};
  geometry_msgs::msg::WrenchStamped wrench;
  wrench.header.stamp.sec = 29;
  wrench.wrench.force.x = 1.0;

  SensorEffects first(config());
  SensorEffects second(config());
  const auto first_joints = first.add_joint_noise(joints);
  const auto second_joints = second.add_joint_noise(joints);
  EXPECT_EQ(first_joints.position, second_joints.position);
  EXPECT_EQ(first_joints.velocity, second_joints.velocity);
  EXPECT_NE(first_joints.position, joints.position);
  EXPECT_EQ(first_joints.header.stamp.sec, 23);
  const auto first_wrench = first.add_wrench_noise(wrench);
  const auto second_wrench = second.add_wrench_noise(wrench);
  EXPECT_DOUBLE_EQ(first_wrench.wrench.force.x, second_wrench.wrench.force.x);
  EXPECT_NE(first_wrench.wrench.force.x, wrench.wrench.force.x);
  EXPECT_EQ(first_wrench.header.stamp.sec, 29);
}

TEST(SensorEffects, RandomStreamsAreIndependentAndLatencyIsBounded) {
  SensorEffects with_extra_rgb(config());
  SensorEffects without_extra_rgb(config());
  static_cast<void>(with_extra_rgb.add_rgb_noise(rgb_image()));
  static_cast<void>(with_extra_rgb.add_rgb_noise(rgb_image()));
  const auto first_depth = with_extra_rgb.add_depth_effects(depth_image({1.0F, 2.0F}));
  const auto second_depth = without_extra_rgb.add_depth_effects(depth_image({1.0F, 2.0F}));
  EXPECT_EQ(first_depth.data, second_depth.data);
  for (int index = 0; index < 100; ++index) {
    const double latency = with_extra_rgb.next_latency_seconds();
    EXPECT_GE(latency, 0.02);
    EXPECT_LE(latency, 0.04);
  }
}

TEST(SensorEffects, RejectsInvalidMessagesAndParameters) {
  auto invalid_config = config();
  invalid_config.latency_min_s = 0.1;
  invalid_config.latency_max_s = 0.01;
  EXPECT_THROW(static_cast<void>(SensorEffects{invalid_config}), std::invalid_argument);
  SensorEffects effects(config());
  auto wrong = rgb_image();
  wrong.encoding = "bgr8";
  EXPECT_THROW(effects.add_rgb_noise(wrong), std::invalid_argument);
  wrong = rgb_image();
  wrong.data.pop_back();
  EXPECT_THROW(effects.add_rgb_noise(wrong), std::invalid_argument);
}

TEST(SensorEffects, DelayedQueueIsBoundedAndStableForEqualDueTimes) {
  DelayedPublisherQueue queue(3);
  std::vector<int> order;
  queue.schedule(20, [&order] { order.push_back(2); });
  queue.schedule(10, [&order] { order.push_back(0); });
  queue.schedule(10, [&order] { order.push_back(1); });
  EXPECT_THROW(queue.schedule(30, [] {}), std::overflow_error);
  EXPECT_EQ(queue.publish_due(9), 0U);
  EXPECT_EQ(queue.publish_due(10), 2U);
  EXPECT_EQ(order, (std::vector<int>{0, 1}));
  EXPECT_EQ(queue.publish_due(20), 1U);
  EXPECT_EQ(order, (std::vector<int>{0, 1, 2}));
}

TEST(SensorEffects, FullResolutionRgbdEffectsMeetThirtyHertzBudget) {
  auto rgb = rgb_image();
  rgb.height = 240;
  rgb.width = 320;
  rgb.step = rgb.width * 3;
  rgb.data.assign(static_cast<std::size_t>(rgb.height) * rgb.step, 127U);
  auto depth = depth_image(std::vector<float>(320U * 240U, 1.0F));
  depth.height = 240;
  depth.width = 320;
  depth.step = depth.width * sizeof(float);
  auto effects_config = config();
  effects_config.depth_dropout_probability = 0.01;
  SensorEffects effects(effects_config);
  static_cast<void>(effects.add_rgb_noise(rgb));
  static_cast<void>(effects.add_depth_effects(depth));

  constexpr int samples = 10;
  const auto start = std::chrono::steady_clock::now();
  for (int index = 0; index < samples; ++index) {
    static_cast<void>(effects.add_rgb_noise(rgb));
    static_cast<void>(effects.add_depth_effects(depth));
  }
  const double average_milliseconds =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count() /
      samples;
  RecordProperty("average_milliseconds", average_milliseconds);
  EXPECT_LT(average_milliseconds, 20.0);
}
