#include <gtest/gtest.h>

#include <boost/property_tree/json_parser.hpp>
#include <boost/property_tree/ptree.hpp>
#include <cmath>
#include <limits>
#include <string>

#include "motion/planner.hpp"

namespace motion {
namespace {

using boost::property_tree::ptree;

template <int Size>
Eigen::Matrix<double, Size, 1> vector_from(const ptree &node) {
  Eigen::Matrix<double, Size, 1> result;
  int index = 0;
  for (const auto &item : node) result(index++) = item.second.get_value<double>();
  return result;
}

PlannerConfig demo_config() {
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

PlannerInput input_from(const ptree &record) {
  PlannerInput input;
  input.q = vector_from<7>(record.get_child("q"));
  input.qdot = vector_from<7>(record.get_child("qdot"));
  const auto &reference = record.get_child("reference");
  input.reference.position = vector_from<3>(reference.get_child("position"));
  input.reference.velocity = vector_from<3>(reference.get_child("velocity"));
  input.reference.acceleration = vector_from<3>(reference.get_child("acceleration"));
  input.reference.position_weight = reference.get<double>("position_weight");
  input.reference.orientation_weight = reference.get<double>("orientation_weight");
  for (const auto &item : record.get_child("obstacles")) {
    DynamicObstacle obstacle;
    obstacle.id = item.second.get<std::string>("id");
    obstacle.center = vector_from<3>(item.second.get_child("center"));
    obstacle.velocity = vector_from<3>(item.second.get_child("velocity"));
    obstacle.acceleration = vector_from<3>(item.second.get_child("acceleration"));
    obstacle.radius = item.second.get<double>("radius");
    input.obstacles.push_back(obstacle);
  }
  input.payload_attached = record.get<bool>("payload_attached");
  input.table_protection = record.get<bool>("table_protection");
  return input;
}

TEST(FabricPlanner, MatchesCorrectedCurvatureCasesAndErrors) {
  ptree oracle;
  boost::property_tree::read_json(MOTION_REFERENCE_PATH, oracle);
  for (const auto &case_node : oracle.get_child("planner_cases")) {
    const auto &record = case_node.second;
    FabricPlanner planner(demo_config());
    if (auto error = record.get_optional<std::string>("expected_error")) {
      PlannerInput input;
      input.q << 0.0, -0.785398, 0.0, -2.356194, 0.0, 1.570796, 0.785398;
      input.qdot << 0.04, -0.03, 0.02, 0.0, -0.01, 0.02, 0.0;
      input.reference.position << 0.48, -0.12, 0.30;
      const int count = record.get<std::string>("name") == "duplicate_obstacle_error" ? 2 : 7;
      for (int i = 0; i < count; ++i) {
        input.obstacles.push_back(
            {i == 1 && count == 2 ? "obstacle_0" : "obstacle_" + std::to_string(i),
             Vector3(0.42 + 0.04 * i, 0.05 - 0.06 * i, 0.22), Vector3::Zero(), Vector3::Zero(),
             0.07});
      }
      EXPECT_THROW(planner.compute(input), FabricEvaluationError) << *error;
      continue;
    }
    const PlannerInput input = input_from(record);
    const PlannerOutput output = planner.compute(input);
    const auto name = record.get<std::string>("name");
    const JointVector expected = vector_from<7>(record.get_child("velocity_command"));
    EXPECT_TRUE(output.velocity.isApprox(expected, 1e-9))
        << name << "\nexpected: " << expected.transpose()
        << "\nactual:   " << output.velocity.transpose();
    EXPECT_EQ(output.table_guard_active, record.get<bool>("table_guard_active"));
  }
}

TEST(FabricPlanner, ResetClearsTableHysteresisAndRejectsNonFiniteInput) {
  FabricPlanner planner(demo_config());
  PlannerInput input;
  input.q.setZero();
  input.qdot.setZero();
  input.reference.position << 0.45, 0.0, 0.35;
  input.q(0) = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(planner.compute(input), FabricEvaluationError);
  planner.reset();
  EXPECT_FALSE(planner.table_guard_active());
}

TEST(FabricPlanner, AppliesTableGuardHysteresisUntilReset) {
  FabricPlanner planner(demo_config());
  PlannerInput input;
  input.q << 1.5900967594206055, -1.4416090329487359, 2.3781322972325523, -1.0388671805269092,
      -0.9667508156750848, 2.4044581773122284, 1.5904106338953703;
  input.reference.position << 0.45, 0.0, 0.35;
  input.table_protection = false;
  EXPECT_TRUE(planner.compute(input).table_guard_active);

  input.q << 2.6022767817049814, -1.10283146751391, 1.899494247888435, -2.157040565314738,
      -0.5972165758987402, 0.5861230054026239, -2.5878806175519458;
  EXPECT_TRUE(planner.compute(input).table_guard_active);
  planner.reset();
  EXPECT_FALSE(planner.compute(input).table_guard_active);
}

TEST(FabricPlanner, MatchesCorrectedCurvatureAtClosedLoopInitialCondition) {
  FabricPlanner planner(demo_config());
  PlannerInput input;
  input.q << 0.0, -0.785398, 0.0, -2.356194, 0.0, 1.570796, 0.785398;
  input.qdot.setZero();
  input.reference.position << 0.5, -0.2, 0.14;
  input.reference.velocity << 0.0, 0.03, 0.0;
  input.reference.acceleration.setZero();
  input.reference.position_weight = 1.0;
  input.reference.orientation_weight = 0.2;
  input.table_protection = false;
  JointVector expected_without_obstacle;
  expected_without_obstacle << -0.13008652733179488, 0.2613977952803848, -0.13588414868034415,
      -0.18259610812586688, -0.09235870493166144, 0.21314254116426135, 0.0;
  const auto actual_without_obstacle = planner.compute(input).velocity;
  EXPECT_TRUE(actual_without_obstacle.isApprox(expected_without_obstacle, 1e-9))
      << "expected: " << expected_without_obstacle.transpose()
      << "\nactual:   " << actual_without_obstacle.transpose();
  planner.reset();
  input.obstacles.push_back({"dynamic_obstacle", Vector3(0.58, 0.25, 0.18),
                             Vector3(0.0, -0.12, 0.0), Vector3::Zero(), 0.07});
  JointVector expected;
  expected << -0.14817333708267547, 0.10492479894710897, -0.23344602436656142, -0.11925846084335305,
      -0.071832742691932086, 0.14887944150421206, 0.0;
  const auto actual = planner.compute(input).velocity;
  EXPECT_TRUE(actual.isApprox(expected, 1e-9))
      << "expected: " << expected.transpose() << "\nactual:   " << actual.transpose();
}

}  // namespace
}  // namespace motion
