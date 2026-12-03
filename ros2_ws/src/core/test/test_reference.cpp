#include <gtest/gtest.h>

#include "core/reference.hpp"

namespace core {
namespace {
WorldSnapshot snapshot(const AppConfig &config) {
  WorldSnapshot value;
  value.robot.q = config.robot.initial_q;
  value.object.position << 0.5, -0.2, 0.03;
  value.object.linear_velocity << 0.0, 0.1, 0.0;
  value.end_effector_position = Eigen::Vector3d(0.5, -0.2, 0.15);
  value.gripper_width = 0.08;
  return value;
}
}  // namespace

TEST(ReferenceGenerator, PreservesMovingTargetAndRateLimitsDescent) {
  const AppConfig config = load_config(PHASE3_CONFIG_PATH);
  InterceptReferenceGenerator generator(config);
  auto state = snapshot(config);
  const auto pregrasp = generator.update(state, PickPlacePhase::kTrackPregrasp, 0.005);
  EXPECT_TRUE(pregrasp.position.isApprox(Eigen::Vector3d(0.5, -0.2, 0.15), 1e-12));
  EXPECT_TRUE(pregrasp.velocity.isApprox(Eigen::Vector3d(0.0, 0.1, 0.0), 1e-12));
  EXPECT_DOUBLE_EQ(pregrasp.orientation_weight, 0.2);
  const auto first = generator.update(state, PickPlacePhase::kDescend, 0.005);
  const auto second = generator.update(state, PickPlacePhase::kDescend, 0.005);
  EXPECT_LE(std::abs(second.position.z() - first.position.z()), 0.001 + 1e-12);
}

TEST(ReferenceGenerator, RejectsInvalidObjectAndNonPositiveStep) {
  const AppConfig config = load_config(PHASE3_CONFIG_PATH);
  InterceptReferenceGenerator generator(config);
  auto state = snapshot(config);
  state.object.valid = false;
  EXPECT_THROW(generator.update(state, PickPlacePhase::kTrackPregrasp, 0.005), StateError);
  state.object.valid = true;
  EXPECT_THROW(generator.update(state, PickPlacePhase::kTrackPregrasp, 0.0), StateError);
}

}  // namespace core
