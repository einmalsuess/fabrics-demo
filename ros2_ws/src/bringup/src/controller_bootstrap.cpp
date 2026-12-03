#include "bringup/controller_bootstrap.hpp"

#include <algorithm>
#include <map>
#include <set>

namespace bringup {

const std::vector<std::string> &required_controllers() {
  static const std::vector<std::string> names{"joint_state_broadcaster",
                                              "force_torque_sensor_broadcaster", "arm_controller",
                                              "gripper_controller"};
  return names;
}

BootstrapResult bootstrap_controllers(ControllerManagerApi &api,
                                      std::chrono::milliseconds timeout) {
  return bootstrap_controllers(api, timeout, required_controllers());
}

BootstrapResult bootstrap_controllers(ControllerManagerApi &api, std::chrono::milliseconds timeout,
                                      const std::vector<std::string> &controllers) {
  if (timeout <= std::chrono::milliseconds::zero()) {
    return {false, "controller service timeout must be positive"};
  }
  if (controllers.empty() ||
      std::any_of(controllers.begin(), controllers.end(),
                  [](const std::string &name) { return name.empty(); }) ||
      std::set<std::string>(controllers.begin(), controllers.end()).size() != controllers.size()) {
    return {false, "required controller names must be unique and non-empty"};
  }
  const auto initial = api.list(timeout);
  if (!initial) return {false, "controller list service timeout"};
  std::map<std::string, std::string> states(initial->begin(), initial->end());
  std::set<std::string> initially_active;
  std::vector<std::string> activate;
  for (const auto &name : controllers) {
    const auto found = states.find(name);
    if (found != states.end() && found->second == "active") {
      initially_active.insert(name);
      continue;
    }
    if (found == states.end()) {
      if (!api.load(name, timeout)) return {false, "failed to load controller: " + name};
      if (!api.configure(name, timeout)) {
        return {false, "failed to configure controller: " + name};
      }
    } else if (found->second == "unconfigured") {
      if (!api.configure(name, timeout)) {
        return {false, "failed to configure controller: " + name};
      }
    } else if (found->second != "inactive") {
      return {false, "controller has unsupported state: " + name + ":" + found->second};
    }
    activate.push_back(name);
  }
  if (activate.empty()) return {true, "controllers already active"};
  if (!api.switch_controllers(activate, {}, timeout)) {
    std::vector<std::string> rollback;
    if (const auto after = api.list(timeout)) {
      for (const auto &[name, state] : *after) {
        if (state == "active" && initially_active.count(name) == 0 &&
            std::find(controllers.begin(), controllers.end(), name) != controllers.end()) {
          rollback.push_back(name);
        }
      }
    } else {
      rollback = activate;
    }
    if (!rollback.empty()) static_cast<void>(api.switch_controllers({}, rollback, timeout));
    return {false, "controller activation failed; partial activation rolled back"};
  }
  const auto final = api.list(timeout);
  if (!final) return {false, "controller verification service timeout"};
  std::map<std::string, std::string> final_states(final->begin(), final->end());
  for (const auto &name : controllers) {
    if (final_states[name] != "active") {
      std::vector<std::string> rollback;
      for (const auto &candidate : activate) {
        if (final_states[candidate] == "active") rollback.push_back(candidate);
      }
      if (!rollback.empty()) static_cast<void>(api.switch_controllers({}, rollback, timeout));
      return {false, "controller activation verification failed: " + name};
    }
  }
  return {true, "required controllers active"};
}

}  // namespace bringup
