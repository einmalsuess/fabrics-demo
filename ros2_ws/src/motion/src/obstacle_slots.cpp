#include "motion/obstacle_slots.hpp"

#include <unordered_set>

#include "motion/errors.hpp"

namespace motion {

ObstacleSlotAssigner::Slots ObstacleSlotAssigner::assign(
    const std::vector<DynamicObstacle> &obstacles) {
  if (obstacles.size() > kCapacity) {
    throw FabricEvaluationError("dynamic obstacle count exceeds compiled capacity");
  }
  std::unordered_set<std::string> active_ids;
  for (const auto &obstacle : obstacles) {
    if (!obstacle.finite()) {
      throw FabricEvaluationError("dynamic obstacle must be finite with a positive radius");
    }
    if (!active_ids.insert(obstacle.id).second) {
      throw FabricEvaluationError("obstacle IDs must be unique");
    }
  }

  std::array<bool, kCapacity> used{};
  for (const auto &item : slots_) used.at(item.second) = true;
  for (const auto &obstacle : obstacles) {
    if (slots_.find(obstacle.id) != slots_.end()) continue;
    std::size_t free_slot = kCapacity;
    for (std::size_t slot = 0; slot < kCapacity; ++slot) {
      if (!used[slot]) {
        free_slot = slot;
        break;
      }
    }
    if (free_slot == kCapacity) {
      throw FabricEvaluationError("dynamic obstacle ID capacity exhausted; reset required");
    }
    slots_.emplace(obstacle.id, free_slot);
    used[free_slot] = true;
  }

  Slots result;
  for (std::size_t slot = 0; slot < kCapacity; ++slot) {
    result[slot] = {"__inactive_" + std::to_string(slot), Vector3(100.0, 100.0, 100.0),
                    Vector3::Zero(), Vector3::Zero(), 1e-3};
  }
  for (const auto &obstacle : obstacles) result.at(slots_.at(obstacle.id)) = obstacle;
  return result;
}

void ObstacleSlotAssigner::reset() noexcept { slots_.clear(); }

}  // namespace motion
