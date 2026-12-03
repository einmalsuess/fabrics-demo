#pragma once

#include <chrono>
#include <optional>
#include <string>
#include <vector>

#include "bringup/planner_helpers.hpp"

namespace bringup {

class ControllerManagerApi {
 public:
  virtual ~ControllerManagerApi() = default;
  virtual std::optional<std::vector<NamedState>> list(std::chrono::milliseconds timeout) = 0;
  virtual bool load(const std::string &name, std::chrono::milliseconds timeout) = 0;
  virtual bool configure(const std::string &name, std::chrono::milliseconds timeout) = 0;
  virtual bool switch_controllers(const std::vector<std::string> &activate,
                                  const std::vector<std::string> &deactivate,
                                  std::chrono::milliseconds timeout) = 0;
};

struct BootstrapResult {
  bool success{};
  std::string message;
};

[[nodiscard]] const std::vector<std::string> &required_controllers();
[[nodiscard]] BootstrapResult bootstrap_controllers(ControllerManagerApi &api,
                                                    std::chrono::milliseconds timeout);
[[nodiscard]] BootstrapResult bootstrap_controllers(ControllerManagerApi &api,
                                                    std::chrono::milliseconds timeout,
                                                    const std::vector<std::string> &controllers);

}  // namespace bringup
