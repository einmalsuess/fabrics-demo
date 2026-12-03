#include <array>
#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <string>

namespace {
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using Trigger = std_srvs::srv::Trigger;

class CameraTrigger : public rclcpp::Node {
 public:
  CameraTrigger() : Node("camera_trigger") {
    const std::array<std::string, 2> names{"camera", "camera_secondary"};
    for (std::size_t i = 0; i < names.size(); ++i) {
      clients_[i] = create_client<Trigger>("/diagnostics/" + names[i] + "/trigger");
      frames_[i] = create_subscription<sensor_msgs::msg::CameraInfo>(
          "/sim/sensors/" + names[i] + "/color/image_raw_info", rclcpp::SensorDataQoS(),
          [this, i](const sensor_msgs::msg::CameraInfo &msg) { receive(i, msg); });
    }
    clock_ = create_subscription<rosgraph_msgs::msg::Clock>(
        "/clock", rclcpp::SensorDataQoS(),
        [this](const rosgraph_msgs::msg::Clock &msg) { ready_ = msg.clock.sec >= 1; });
    timer_ = create_wall_timer(2ms, [this] { request(); });
  }

 private:
  void receive(std::size_t camera, const sensor_msgs::msg::CameraInfo &msg) {
    if (camera != camera_ || !pending_) return;
    const auto stamp = rclcpp::Time(msg.header.stamp).nanoseconds();
    if (stamp <= last_stamp_) return;
    last_stamp_ = stamp;
    pending_.reset();
    camera_ = (camera_ + 1) % clients_.size();
  }

  void request() {
    if (!ready_) return;
    const auto now = Clock::now();
    if (pending_) {
      if (now - *pending_ <= 2s) return;
      RCLCPP_WARN(get_logger(), "Camera %zu capture timed out; retrying", camera_);
      clients_[camera_]->remove_pending_request(request_id_);
      pending_.reset();
    }
    if (now - last_request_ < 34ms || !clients_[0]->service_is_ready() ||
        !clients_[1]->service_is_ready())
      return;

    pending_ = last_request_ = now;
    const auto generation = ++generation_;
    request_id_ = clients_[camera_]
                      ->async_send_request(
                          std::make_shared<Trigger::Request>(),
                          [this, generation](rclcpp::Client<Trigger>::SharedFuture response) {
                            if (generation == generation_ && pending_ && !response.get()->success) {
                              pending_.reset();
                              RCLCPP_WARN(get_logger(), "Camera %zu trigger rejected", camera_);
                            }
                          })
                      .request_id;
  }

  std::array<rclcpp::Client<Trigger>::SharedPtr, 2> clients_;
  std::array<rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr, 2> frames_;
  rclcpp::Subscription<rosgraph_msgs::msg::Clock>::SharedPtr clock_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::size_t camera_{0};
  bool ready_{false};
  std::int64_t last_stamp_{-1};
  std::int64_t request_id_{0};
  std::uint64_t generation_{0};
  std::optional<Clock::time_point> pending_;
  Clock::time_point last_request_{};
};
}  // namespace

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CameraTrigger>());
  rclcpp::shutdown();
}
