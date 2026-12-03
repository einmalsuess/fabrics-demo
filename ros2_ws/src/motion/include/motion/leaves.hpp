#pragma once

#include <casadi/casadi.hpp>
#include <cstddef>

#include "motion/differential_geometry.hpp"

namespace motion {

struct LeafParameters {
  double collision_finsler_gain{0.5};
  double attractor_potential_gain{60.0};
  double damper_beta_gain{6.5};
  double goal_epsilon{0.02};

  void validate() const;
};

struct LeafTerms {
  casadi::SX geometry;
  casadi::SX metric;
  casadi::SX force;
  WeightedGeometry weighted;
};

struct FabricLeaf {
  casadi::SX task_position;
  casadi::SX task_velocity;
  LeafTerms terms;
  WeightedGeometry contribution;
};

enum class JointLimitSide { kLower, kUpper };

[[nodiscard]] LeafTerms makeAttractorTerms(const casadi::SX &task_position,
                                           const casadi::SX &task_velocity,
                                           const casadi::SX &weight,
                                           const LeafParameters &parameters);

[[nodiscard]] LeafTerms makeCollisionTerms(const casadi::SX &task_position,
                                           const casadi::SX &task_velocity, double finsler_gain);

[[nodiscard]] LeafTerms makePlaneTerms(const casadi::SX &task_position,
                                       const casadi::SX &task_velocity);

[[nodiscard]] LeafTerms makeJointLimitTerms(const casadi::SX &task_position,
                                            const casadi::SX &task_velocity);

[[nodiscard]] FabricLeaf makeDynamicAttractorLeaf(const casadi::SX &q, const casadi::SX &qdot,
                                                  const casadi::SX &link_position,
                                                  const casadi::SX &reference,
                                                  const casadi::SX &reference_velocity,
                                                  const casadi::SX &reference_acceleration,
                                                  const casadi::SX &weight,
                                                  const LeafParameters &parameters);

[[nodiscard]] FabricLeaf makeDynamicSphereLeaf(
    const casadi::SX &q, const casadi::SX &qdot, const casadi::SX &link_position,
    const casadi::SX &obstacle_center, const casadi::SX &obstacle_velocity,
    const casadi::SX &obstacle_acceleration, const casadi::SX &obstacle_radius,
    const casadi::SX &body_radius, const LeafParameters &parameters);

[[nodiscard]] FabricLeaf makePlaneLeaf(const casadi::SX &q, const casadi::SX &qdot,
                                       const casadi::SX &link_position, const casadi::SX &plane,
                                       const casadi::SX &body_radius);

[[nodiscard]] FabricLeaf makeJointLimitLeaf(const casadi::SX &q, const casadi::SX &qdot,
                                            std::size_t joint_index, double limit,
                                            JointLimitSide side);

[[nodiscard]] casadi::SX damperBeta(const casadi::SX &relative_position,
                                    const casadi::SX &acceleration_execution,
                                    const casadi::SX &acceleration_leaf,
                                    const LeafParameters &parameters);

}  // namespace motion
