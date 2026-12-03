#include <gtest/gtest.h>

#include <algorithm>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "bringup/controller_bootstrap.hpp"

using namespace bringup;

class FakeApi final : public ControllerManagerApi {
 public:
  std::map<std::string, std::string> states;
  std::vector<std::string> calls;
  bool timeout_list{false};
  bool fail_switch{false};

  std::optional<std::vector<NamedState>> list(std::chrono::milliseconds) override {
    calls.push_back("list");
    if (timeout_list) return std::nullopt;
    return std::vector<NamedState>(states.begin(), states.end());
  }
  bool load(const std::string &name, std::chrono::milliseconds) override {
    calls.push_back("load:" + name);
    states[name] = "unconfigured";
    return true;
  }
  bool configure(const std::string &name, std::chrono::milliseconds) override {
    calls.push_back("configure:" + name);
    states[name] = "inactive";
    return true;
  }
  bool switch_controllers(const std::vector<std::string> &activate,
                          const std::vector<std::string> &deactivate,
                          std::chrono::milliseconds) override {
    calls.push_back(deactivate.empty() ? "activate" : "rollback");
    for (const auto &name : activate) states[name] = "active";
    for (const auto &name : deactivate) states[name] = "inactive";
    if (fail_switch && deactivate.empty()) return false;
    return true;
  }
};

TEST(ControllerBootstrap, IsIdempotentWhenAlreadyActive) {
  FakeApi api;
  for (const auto &name : required_controllers()) api.states[name] = "active";
  const auto result = bootstrap_controllers(api, std::chrono::seconds(1));
  EXPECT_TRUE(result.success);
  EXPECT_EQ(api.calls, (std::vector<std::string>{"list"}));
}

TEST(ControllerBootstrap, ReportsServiceTimeout) {
  FakeApi api;
  api.timeout_list = true;
  const auto result = bootstrap_controllers(api, std::chrono::milliseconds(10));
  EXPECT_FALSE(result.success);
  EXPECT_NE(result.message.find("timeout"), std::string::npos);
}

TEST(ControllerBootstrap, LoadsConfiguresAndRollsBackPartialActivation) {
  FakeApi api;
  api.fail_switch = true;
  const auto result = bootstrap_controllers(api, std::chrono::seconds(1));
  EXPECT_FALSE(result.success);
  EXPECT_NE(std::find(api.calls.begin(), api.calls.end(), "rollback"), api.calls.end());
  for (const auto &name : required_controllers()) EXPECT_NE(api.states[name], "active");
}

TEST(ControllerBootstrap, SupportsDriverSpecificControllerSets) {
  FakeApi api;
  const std::vector<std::string> arm_driver_controllers{"joint_state_broadcaster",
                                                        "arm_controller"};
  const auto result = bootstrap_controllers(api, std::chrono::seconds(1), arm_driver_controllers);
  EXPECT_TRUE(result.success);
  EXPECT_EQ(api.states.size(), arm_driver_controllers.size());
  for (const auto &name : arm_driver_controllers) EXPECT_EQ(api.states[name], "active");
}
