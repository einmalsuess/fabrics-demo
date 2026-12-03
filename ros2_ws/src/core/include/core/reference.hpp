#pragma once

#include <optional>

#include "core/config.hpp"
#include "core/state.hpp"

namespace core {

class InterceptReferenceGenerator {
 public:
  explicit InterceptReferenceGenerator(const AppConfig &config) : config_(config) { reset(); }
  void reset();
  [[nodiscard]] bool is_reachable_window(const WorldSnapshot &snapshot) const;
  [[nodiscard]] motion::DynamicReference update(const WorldSnapshot &snapshot,
                                                             PickPlacePhase phase, double dt);

 private:
  AppConfig config_;
  std::optional<PickPlacePhase> phase_;
  double vertical_offset_{};
  std::optional<motion::DynamicReference> last_reference_, transition_start_;
  double transition_elapsed_{};
  static constexpr double kTransitionDuration = 0.25;
  std::optional<Eigen::Vector2d> retreat_xy_;
  std::optional<Eigen::Vector3d> release_position_;
  [[nodiscard]] motion::DynamicReference object_reference(const WorldSnapshot &,
                                                                       double, double,
                                                                       double = 1.0) const;
  [[nodiscard]] motion::DynamicReference smooth(motion::DynamicReference,
                                                             bool, double);
};

}  // namespace core
