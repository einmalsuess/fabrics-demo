#pragma once

#include <casadi/casadi.hpp>

#include "motion/leaves.hpp"
#include "motion/obstacle_slots.hpp"
#include "motion/panda_kinematics.hpp"
#include "motion/types.hpp"

namespace motion {

class FabricPlanner {
 public:
  explicit FabricPlanner(PlannerConfig config, LeafParameters leaf_parameters = LeafParameters{});

  [[nodiscard]] PlannerOutput compute(const PlannerInput &input);
  void reset() noexcept;
  [[nodiscard]] bool table_guard_active() const noexcept { return table_guard_active_; }

 private:
  PlannerConfig config_;
  LeafParameters leaf_parameters_;
  PandaKinematics kinematics_;
  ObstacleSlotAssigner slot_assigner_;
  casadi::Function evaluation_;
  bool table_guard_active_{false};

  [[nodiscard]] casadi::Function build_graph() const;
};

}  // namespace motion
