#pragma once

#include "core/config.hpp"
#include "core/state.hpp"

namespace core {
class PickPlaceFsm {
 public:
  explicit PickPlaceFsm(const AppConfig &config) : config_(config) { reset(); }
  void reset();
  void restore_phase(PickPlacePhase phase, double entry_time);
  void interrupt_dwell() noexcept { dwell_since_.reset(); }
  [[nodiscard]] TaskDirective update(const WorldSnapshot &snapshot);
  [[nodiscard]] PickPlacePhase phase() const noexcept { return phase_; }
  [[nodiscard]] const std::string &failure_reason() const noexcept { return failure_reason_; }

 private:
  AppConfig config_;
  PickPlacePhase phase_{};
  double entry_time_{}, start_time_{}, last_time_{};
  int grasp_attempts_{};
  std::string failure_reason_;
  std::optional<double> dwell_since_;
  void transition(PickPlacePhase, double, std::string reason = {});
  [[nodiscard]] TaskDirective directive() const;
  [[nodiscard]] std::pair<bool, PickPlacePhase> condition(const WorldSnapshot &) const;
};
}  // namespace core
