#pragma once

#include "motion/panda_kinematics.hpp"
#include "core/config.hpp"
#include "core/state.hpp"

namespace core {
class GraspManager {
 public:
  explicit GraspManager(const AppConfig &config) : config_(config) { reset(); }
  void reset();
  [[nodiscard]] GraspDecision update(const WorldSnapshot &, const TaskDirective &);

 private:
  AppConfig config_;
  motion::PandaKinematics kinematics_;
  int contact_dwell_{}, release_dwell_{};
  bool active_{}, ever_grasped_{};
  std::optional<Eigen::Matrix4d> hand_to_object_;
  [[nodiscard]] Eigen::Matrix4d relative_transform(const WorldSnapshot &) const;
};
}  // namespace core
