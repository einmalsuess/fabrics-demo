#include <gtest/gtest.h>

#include "perception/tracker.hpp"
using namespace perception;
TEST(Tracker, EstimatesBoundsAndInvalidates) {
  MultiTargetTracker tracker(.2, .15, 5, .5);
  TrackedState s;
  for (auto [time, x] :
       std::vector<std::pair<double, double>>{{0, 0}, {.04, .004}, {.11, .011}, {.2, .02}})
    s = tracker.update(
        {"target", time, Eigen::Vector3d(x, 0, 1), Eigen::Matrix3d::Identity() * 1e-4});
  EXPECT_NEAR(s.velocity.x(), .1, .03);
  EXPECT_THROW(
      tracker.update({"target", .19, Eigen::Vector3d::Zero(), Eigen::Matrix3d::Identity()}),
      PerceptionError);
  EXPECT_FALSE(tracker.predict("target", .36).valid);
}
TEST(Tracker, MissesAndSeedHaveExplicitSemantics) {
  MultiTargetTracker tracker(.2, .15, 5, .5);
  static_cast<void>(
      tracker.update({"o", 1, Eigen::Vector3d::Zero(), Eigen::Matrix3d::Identity() * 1e-4}));
  for (int i = 0; i < 5; ++i) tracker.missed("o");
  EXPECT_FALSE(tracker.predict("o", 1.01).valid);
  TrackedState state{"o",
                     2,
                     Eigen::Vector3d(1, 2, 3),
                     Eigen::Vector3d(.1, 0, 0),
                     Eigen::Vector3d::Zero(),
                     Eigen::Matrix3d::Identity() * 4e-6,
                     true};
  tracker.seed(state);
  EXPECT_TRUE(tracker.predict("o", 2).position.isApprox(state.position));
}
TEST(Tracker, DefaultSpeedLimitIsUnbounded) {
  MultiTargetTracker tracker(.2, .15, 5);
  static_cast<void>(
      tracker.update({"o", 0, Eigen::Vector3d::Zero(), Eigen::Matrix3d::Identity() * 1e-4}));
  EXPECT_NO_THROW(
      tracker.update({"o", .01, Eigen::Vector3d(1, 0, 0), Eigen::Matrix3d::Identity() * 1e-4}));
}
