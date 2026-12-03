#include <chrono>
#include <controller_manager_msgs/srv/configure_controller.hpp>
#include <controller_manager_msgs/srv/list_controllers.hpp>
#include <controller_manager_msgs/srv/load_controller.hpp>
#include <controller_manager_msgs/srv/switch_controller.hpp>
#include <memory>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <vector>

#include "bringup/controller_bootstrap.hpp"

namespace bringup {

class BootstrapNode final : public rclcpp::Node {
 public:
  BootstrapNode() : Node("controller_bootstrap") {
    timeout_ = std::chrono::milliseconds(
        static_cast<long long>(1000. * declare_parameter("service_timeout_s", 60.0)));
    if (timeout_ <= std::chrono::milliseconds::zero()) {
      throw std::invalid_argument("service_timeout_s must be positive");
    }
    required_controllers_ =
        declare_parameter<std::vector<std::string>>("required_controllers", required_controllers());
    list_client = create_client<controller_manager_msgs::srv::ListControllers>(
        "/controller_manager/list_controllers");
    load_client = create_client<controller_manager_msgs::srv::LoadController>(
        "/controller_manager/load_controller");
    configure_client = create_client<controller_manager_msgs::srv::ConfigureController>(
        "/controller_manager/configure_controller");
    switch_client = create_client<controller_manager_msgs::srv::SwitchController>(
        "/controller_manager/switch_controller");
  }
  std::chrono::milliseconds timeout() const { return timeout_; }
  const std::vector<std::string> &controllers() const { return required_controllers_; }
  rclcpp::Client<controller_manager_msgs::srv::ListControllers>::SharedPtr list_client;
  rclcpp::Client<controller_manager_msgs::srv::LoadController>::SharedPtr load_client;
  rclcpp::Client<controller_manager_msgs::srv::ConfigureController>::SharedPtr configure_client;
  rclcpp::Client<controller_manager_msgs::srv::SwitchController>::SharedPtr switch_client;

 private:
  std::chrono::milliseconds timeout_;
  std::vector<std::string> required_controllers_;
};

class RosControllerManagerApi final : public ControllerManagerApi {
 public:
  explicit RosControllerManagerApi(std::shared_ptr<BootstrapNode> node) : node_(std::move(node)) {}

  std::optional<std::vector<NamedState>> list(std::chrono::milliseconds timeout) override {
    if (!node_->list_client->wait_for_service(timeout)) return std::nullopt;
    auto future = node_->list_client->async_send_request(
        std::make_shared<controller_manager_msgs::srv::ListControllers::Request>());
    if (rclcpp::spin_until_future_complete(node_, future, timeout) !=
        rclcpp::FutureReturnCode::SUCCESS)
      return std::nullopt;
    const auto response = future.get();
    return controller_states(*response);
  }

  bool load(const std::string &name, std::chrono::milliseconds timeout) override {
    if (!node_->load_client->wait_for_service(timeout)) return false;
    auto request = std::make_shared<controller_manager_msgs::srv::LoadController::Request>();
    request->name = name;
    auto future = node_->load_client->async_send_request(request);
    return rclcpp::spin_until_future_complete(node_, future, timeout) ==
               rclcpp::FutureReturnCode::SUCCESS &&
           future.get()->ok;
  }

  bool configure(const std::string &name, std::chrono::milliseconds timeout) override {
    if (!node_->configure_client->wait_for_service(timeout)) return false;
    auto request = std::make_shared<controller_manager_msgs::srv::ConfigureController::Request>();
    request->name = name;
    auto future = node_->configure_client->async_send_request(request);
    return rclcpp::spin_until_future_complete(node_, future, timeout) ==
               rclcpp::FutureReturnCode::SUCCESS &&
           future.get()->ok;
  }

  bool switch_controllers(const std::vector<std::string> &activate,
                          const std::vector<std::string> &deactivate,
                          std::chrono::milliseconds timeout) override {
    if (!node_->switch_client->wait_for_service(timeout)) return false;
    auto request = std::make_shared<controller_manager_msgs::srv::SwitchController::Request>();
    request->activate_controllers = activate;
    request->deactivate_controllers = deactivate;
    request->strictness = controller_manager_msgs::srv::SwitchController::Request::STRICT;
    request->activate_asap = true;
    request->timeout.sec = static_cast<std::int32_t>(timeout.count() / 1000);
    request->timeout.nanosec = static_cast<std::uint32_t>((timeout.count() % 1000) * 1000000);
    auto future = node_->switch_client->async_send_request(request);
    return rclcpp::spin_until_future_complete(node_, future, timeout) ==
               rclcpp::FutureReturnCode::SUCCESS &&
           future.get()->ok;
  }

 private:
  std::shared_ptr<BootstrapNode> node_;
};

}  // namespace bringup

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<bringup::BootstrapNode>();
    bringup::RosControllerManagerApi api(node);
    const auto result = bringup::bootstrap_controllers(api, node->timeout(),
                                                                              node->controllers());
    if (!result.success) {
      RCLCPP_ERROR(node->get_logger(), "%s", result.message.c_str());
      rclcpp::shutdown();
      return 1;
    }
    RCLCPP_INFO(node->get_logger(), "%s", result.message.c_str());
  } catch (const std::exception &error) {
    RCLCPP_FATAL(rclcpp::get_logger("controller_bootstrap"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
