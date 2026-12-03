#include <gtest/gtest.h>

#include <array>
#include <string>
#include <vector>

#include "motion/obstacle_slots.hpp"

namespace motion {
namespace {

DynamicObstacle obstacle(std::string id, double x) {
  DynamicObstacle value;
  value.id = std::move(id);
  value.center = Vector3{x, 0.0, 0.2};
  value.radius = 0.07;
  return value;
}

TEST(ObstacleSlotAssigner, PreservesSlotsAcrossReorderingAndTemporaryAbsence) {
  ObstacleSlotAssigner assigner;
  auto first = assigner.assign({obstacle("a", 0.1), obstacle("b", 0.2)});
  EXPECT_EQ(first[0].id, "a");
  EXPECT_EQ(first[1].id, "b");

  auto reordered = assigner.assign({obstacle("b", 0.3), obstacle("a", 0.4)});
  EXPECT_EQ(reordered[0].id, "a");
  EXPECT_DOUBLE_EQ(reordered[0].center.x(), 0.4);
  EXPECT_EQ(reordered[1].id, "b");

  auto absent = assigner.assign({obstacle("b", 0.5)});
  EXPECT_EQ(absent[0].id, "__inactive_0");
  EXPECT_EQ(absent[1].id, "b");
  EXPECT_EQ(absent[0].center, Vector3(100.0, 100.0, 100.0));
  EXPECT_DOUBLE_EQ(absent[0].radius, 1e-3);

  auto returned = assigner.assign({obstacle("a", 0.6)});
  EXPECT_EQ(returned[0].id, "a");
  EXPECT_EQ(returned[1].id, "__inactive_1");
}

TEST(ObstacleSlotAssigner, EnforcesCapacityDuplicatesAndReset) {
  ObstacleSlotAssigner assigner;
  EXPECT_THROW(assigner.assign({obstacle("a", 0.1), obstacle("a", 0.2)}), FabricEvaluationError);

  std::vector<DynamicObstacle> seven;
  for (int i = 0; i < 7; ++i) seven.push_back(obstacle(std::to_string(i), i));
  EXPECT_THROW(assigner.assign(seven), FabricEvaluationError);

  std::vector<DynamicObstacle> six(seven.begin(), seven.begin() + 6);
  EXPECT_NO_THROW(assigner.assign(six));
  EXPECT_THROW(assigner.assign({obstacle("new", 9.0)}), FabricEvaluationError);
  assigner.reset();
  auto reset = assigner.assign({obstacle("new", 9.0)});
  EXPECT_EQ(reset[0].id, "new");
}

}  // namespace
}  // namespace motion
