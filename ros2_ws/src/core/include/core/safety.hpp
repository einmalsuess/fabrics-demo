#pragma once

#include "core/config.hpp"
#include "core/state.hpp"

namespace core {
struct SafetyResult {
  motion::JointVector qdot_command{motion::JointVector::Zero()};
  bool abort{};
  std::string reason;
};
class SafetySupervisor {
 public:
  explicit SafetySupervisor(const AppConfig &config) : config_(config) { reset(); }
  void reset();
  [[nodiscard]] SafetyResult filter(const WorldSnapshot &, const motion::JointVector &,
                                    bool enforce_obstacle_clearance = true);

 private:
  AppConfig config_;
  motion::JointVector previous_;
  int saturation_count_{};
};
}  // namespace core
