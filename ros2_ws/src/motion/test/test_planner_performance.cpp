#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <vector>

#include "motion/planner.hpp"

namespace motion {
namespace {

PlannerConfig configuration() {
  PlannerConfig config;
  config.time_step = 0.005;
  config.body_radius = 0.09;
  config.hand_radius = 0.08;
  config.payload_hand_radius = 0.12;
  config.minimum_clearance = 0.03;
  config.dynamic_obstacle_buffer = 0.025;
  config.table_hand_radius = 0.06;
  config.velocity_limits << 1.8, 1.8, 1.8, 1.8, 2.0, 2.0, 2.0;
  config.joint_limits << -2.7973, 2.7973, -1.6628, 1.6628, -2.7973, 2.7973, -3.0018, -0.1698,
      -2.7973, 2.7973, 0.1175, 3.6525, -2.7973, 2.7973;
  config.collision_links = {"panda_link3", "panda_link4", "panda_link5",
                            "panda_link6", "panda_link7", "panda_link9"};
  return config;
}

PlannerInput input() {
  PlannerInput value;
  value.q << 0.0, -0.785398, 0.0, -2.356194, 0.0, 1.570796, 0.785398;
  value.qdot << 0.04, -0.03, 0.02, 0.0, -0.01, 0.02, 0.0;
  value.reference.position << 0.48, -0.12, 0.30;
  value.reference.velocity << 0.03, 0.0, 0.0;
  value.reference.acceleration << 0.0, 0.01, 0.0;
  value.obstacles.push_back({"crossing", Vector3(0.42, 0.05, 0.22), Vector3(0.0, 0.12, 0.0),
                             Vector3(0.0, -0.03, 0.0), 0.07});
  return value;
}

TEST(FabricPlannerPerformance, CachedGraphMeetsFiveMillisecondP99Budget) {
  FabricPlanner planner(configuration());
  const PlannerInput value = input();
  for (int index = 0; index < 100; ++index) ASSERT_TRUE(planner.compute(value).finite());

  std::vector<double> microseconds;
  microseconds.reserve(10000);
  for (int index = 0; index < 10000; ++index) {
    const auto start = std::chrono::steady_clock::now();
    const PlannerOutput output = planner.compute(value);
    const auto end = std::chrono::steady_clock::now();
    ASSERT_TRUE(output.finite());
    microseconds.push_back(std::chrono::duration<double, std::micro>(end - start).count());
  }
  std::sort(microseconds.begin(), microseconds.end());
  const double p99_milliseconds = microseconds[9899] / 1000.0;
  RecordProperty("host_architecture", CMAKE_SYSTEM_PROCESSOR_VALUE);
  RecordProperty("p99_milliseconds", p99_milliseconds);
  EXPECT_LT(p99_milliseconds, 5.0);
}

}  // namespace
}  // namespace motion
