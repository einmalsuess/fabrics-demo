#pragma once

#include <Eigen/Core>
#include <array>
#include <casadi/casadi.hpp>
#include <string>
#include <string_view>
#include <unordered_map>

#include "motion/types.hpp"

namespace motion {

class PandaKinematics {
 public:
  using Transform = Eigen::Matrix4d;
  using TranslationJacobian = Eigen::Matrix<double, 3, 7>;

  PandaKinematics();

  [[nodiscard]] Transform transform(const JointVector &q, std::string_view frame) const;
  [[nodiscard]] TranslationJacobian translation_jacobian(const JointVector &q,
                                                         std::string_view frame) const;
  [[nodiscard]] casadi::SX transform(const casadi::SX &q, std::string_view frame) const;

  [[nodiscard]] static constexpr std::array<std::string_view, 7> supported_frames() {
    return {"panda_link3", "panda_link4", "panda_link5", "panda_link6",
            "panda_link7", "panda_link9", "panda_grasp"};
  }

 private:
  std::unordered_map<std::string, casadi::Function> transform_functions_;
  std::unordered_map<std::string, casadi::Function> jacobian_functions_;
};

}  // namespace motion
