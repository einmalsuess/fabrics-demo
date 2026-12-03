#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <memory>
#include <rclcpp/executors/multi_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <stdexcept>
#include <string>

#include "simulation/sensor_effects.hpp"

namespace simulation {

class SimulatedSensorDriver final : public rclcpp::Node {
 public:
  SimulatedSensorDriver()
      : Node("simulated_sensor_driver"), effects_(read_config()), pending_(read_capacity()) {
    const auto sensor_qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort();
    rgb_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    depth_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    fast_sensor_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    publish_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions rgb_options;
    rgb_options.callback_group = rgb_group_;
    rclcpp::SubscriptionOptions depth_options;
    depth_options.callback_group = depth_group_;
    rclcpp::SubscriptionOptions fast_options;
    fast_options.callback_group = fast_sensor_group_;
    rgb_publisher_ = create_publisher<sensor_msgs::msg::Image>("/camera/color/image_raw", 10);
    depth_publisher_ =
        create_publisher<sensor_msgs::msg::Image>("/camera/depth/image_rect_raw", 10);
    info_publisher_ =
        create_publisher<sensor_msgs::msg::CameraInfo>("/camera/color/camera_info", 10);
    joint_publisher_ = create_publisher<sensor_msgs::msg::JointState>("/joint_states", 50);
    raw_wrench_publisher_ =
        create_publisher<geometry_msgs::msg::WrenchStamped>("/wrist/raw_wrench", 50);
    wrench_publisher_ =
        create_publisher<geometry_msgs::msg::WrenchStamped>("/wrist/force_torque", 50);

    rgb_subscription_ = create_subscription<sensor_msgs::msg::Image>(
        "/sim/sensors/camera/color/image_raw", sensor_qos,
        [this](sensor_msgs::msg::Image::ConstSharedPtr message) {
          protect([&] { schedule(rgb_publisher_, effects_.add_rgb_noise(*message)); });
        },
        rgb_options);
    depth_subscription_ = create_subscription<sensor_msgs::msg::Image>(
        "/sim/sensors/camera/depth/image_rect_raw", sensor_qos,
        [this](sensor_msgs::msg::Image::ConstSharedPtr message) {
          protect([&] { schedule(depth_publisher_, effects_.add_depth_effects(*message)); });
        },
        depth_options);
    info_subscription_ = create_subscription<sensor_msgs::msg::CameraInfo>(
        "/sim/sensors/camera/color/image_raw_info", sensor_qos,
        [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr message) {
          protect([&] { schedule(info_publisher_, *message); });
        },
        fast_options);
    if (declare_parameter("secondary_camera_enabled", false)) {
      const auto rgb =
          create_publisher<sensor_msgs::msg::Image>("/camera_secondary/color/image_raw", 10);
      const auto depth =
          create_publisher<sensor_msgs::msg::Image>("/camera_secondary/depth/image_rect_raw", 10);
      const auto info =
          create_publisher<sensor_msgs::msg::CameraInfo>("/camera_secondary/color/camera_info", 10);
      secondary_rgb_subscription_ = create_subscription<sensor_msgs::msg::Image>(
          "/sim/sensors/camera_secondary/color/image_raw", sensor_qos,
          [this, rgb](sensor_msgs::msg::Image::ConstSharedPtr message) {
            protect([&] { schedule(rgb, effects_.add_rgb_noise(*message)); });
          },
          rgb_options);
      secondary_depth_subscription_ = create_subscription<sensor_msgs::msg::Image>(
          "/sim/sensors/camera_secondary/depth/image_rect_raw", sensor_qos,
          [this, depth](sensor_msgs::msg::Image::ConstSharedPtr message) {
            protect([&] { schedule(depth, effects_.add_depth_effects(*message)); });
          },
          depth_options);
      secondary_info_subscription_ = create_subscription<sensor_msgs::msg::CameraInfo>(
          "/sim/sensors/camera_secondary/color/image_raw_info", sensor_qos,
          [this, info](sensor_msgs::msg::CameraInfo::ConstSharedPtr message) {
            protect([&] { schedule(info, *message); });
          },
          fast_options);
    }
    joint_subscription_ = create_subscription<sensor_msgs::msg::JointState>(
        "/joint_state_broadcaster/joint_states", sensor_qos,
        [this](sensor_msgs::msg::JointState::ConstSharedPtr message) {
          protect([&] { schedule(joint_publisher_, effects_.add_joint_noise(*message)); });
        },
        fast_options);
    raw_wrench_subscription_ = create_subscription<geometry_msgs::msg::WrenchStamped>(
        "/force_torque_sensor_broadcaster/wrench", sensor_qos,
        [this](geometry_msgs::msg::WrenchStamped::ConstSharedPtr message) {
          protect([&] { schedule(raw_wrench_publisher_, *message); });
        },
        fast_options);
    wrench_subscription_ = create_subscription<geometry_msgs::msg::WrenchStamped>(
        "/sim/sensors/wrist/external_wrench", sensor_qos,
        [this](geometry_msgs::msg::WrenchStamped::ConstSharedPtr message) {
          protect([&] { schedule(wrench_publisher_, effects_.add_wrench_noise(*message)); });
        },
        fast_options);
    publish_timer_ = create_wall_timer(
        std::chrono::milliseconds(2),
        [this] {
          protect([this] { static_cast<void>(pending_.publish_due(now().nanoseconds())); });
        },
        publish_group_);
  }

 private:
  SensorEffectConfig read_config() {
    SensorEffectConfig config;
    const auto seed =
        declare_parameter<std::int64_t>("sensor_seed", static_cast<std::int64_t>(config.seed));
    if (seed < 0) {
      throw std::invalid_argument("sensor_seed must be nonnegative");
    }
    config.seed = static_cast<std::uint64_t>(seed);
    config.rgb_sigma = declare_parameter("rgb_sigma", config.rgb_sigma);
    config.depth_sigma_m = declare_parameter("depth_sigma_m", config.depth_sigma_m);
    config.depth_dropout_probability =
        declare_parameter("depth_dropout_probability", config.depth_dropout_probability);
    config.joint_position_sigma_rad =
        declare_parameter("joint_position_sigma_rad", config.joint_position_sigma_rad);
    config.joint_velocity_sigma_rad_s =
        declare_parameter("joint_velocity_sigma_rad_s", config.joint_velocity_sigma_rad_s);
    config.wrench_force_sigma_n =
        declare_parameter("wrench_force_sigma_n", config.wrench_force_sigma_n);
    config.wrench_torque_sigma_nm =
        declare_parameter("wrench_torque_sigma_nm", config.wrench_torque_sigma_nm);
    config.latency_min_s = declare_parameter("latency_min_s", config.latency_min_s);
    config.latency_max_s = declare_parameter("latency_max_s", config.latency_max_s);
    return config;
  }

  std::size_t read_capacity() {
    const auto capacity = declare_parameter<std::int64_t>("max_pending_messages", 4096);
    if (capacity <= 0) {
      throw std::invalid_argument("max_pending_messages must be positive");
    }
    return static_cast<std::size_t>(capacity);
  }

  template <typename Message>
  void schedule(const typename rclcpp::Publisher<Message>::SharedPtr &publisher,
                const Message &message) {
    const auto delay =
        static_cast<std::int64_t>(std::llround(effects_.next_latency_seconds() * 1.0e9));
    const auto due = now().nanoseconds() + delay;
    pending_.schedule(due, [publisher, message] { publisher->publish(message); });
  }

  template <typename Callback>
  void protect(Callback &&callback) {
    try {
      callback();
    } catch (const std::exception &error) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000,
                            "dropping simulated sensor sample: %s", error.what());
    }
  }

  SensorEffects effects_;
  DelayedPublisherQueue pending_;
  rclcpp::CallbackGroup::SharedPtr rgb_group_, depth_group_, fast_sensor_group_, publish_group_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr rgb_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr depth_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr info_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_publisher_;
  rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr raw_wrench_publisher_;
  rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr wrench_publisher_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr rgb_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr secondary_rgb_subscription_,
      secondary_depth_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr secondary_info_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_subscription_;
  rclcpp::Subscription<geometry_msgs::msg::WrenchStamped>::SharedPtr raw_wrench_subscription_;
  rclcpp::Subscription<geometry_msgs::msg::WrenchStamped>::SharedPtr wrench_subscription_;
  rclcpp::TimerBase::SharedPtr publish_timer_;
};

}  // namespace simulation

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<simulation::SimulatedSensorDriver>();
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4U);
    executor.add_node(node);
    executor.spin();
  } catch (const std::exception &error) {
    RCLCPP_FATAL(rclcpp::get_logger("simulated_sensor_driver"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
