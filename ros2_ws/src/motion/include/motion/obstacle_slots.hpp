#pragma once

#include <array>
#include <cstddef>
#include <string>
#include <unordered_map>
#include <vector>

#include "motion/types.hpp"

namespace motion {

class ObstacleSlotAssigner {
 public:
  static constexpr std::size_t kCapacity = 6;
  using Slots = std::array<DynamicObstacle, kCapacity>;

  [[nodiscard]] Slots assign(const std::vector<DynamicObstacle> &obstacles);
  void reset() noexcept;

 private:
  std::unordered_map<std::string, std::size_t> slots_;
};

}  // namespace motion
