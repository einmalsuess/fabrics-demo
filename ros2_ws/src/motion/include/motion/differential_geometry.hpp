#pragma once

#include <casadi/casadi.hpp>

namespace motion {

inline constexpr double kFabricEpsilon = 1e-6;

struct DifferentialMap {
  casadi::SX phi;
  casadi::SX jacobian;
  casadi::SX jacobian_dot;
  casadi::SX velocity;
  casadi::SX jdot_qdot;

  DifferentialMap(const casadi::SX &phi_expression, const casadi::SX &q, const casadi::SX &qdot,
                  double jdot_sign = 1.0);
};

struct DynamicDifferentialMap {
  casadi::SX phi;
  casadi::SX velocity;
  casadi::SX reference_acceleration;

  DynamicDifferentialMap(const casadi::SX &q, const casadi::SX &qdot, const casadi::SX &reference,
                         const casadi::SX &reference_velocity,
                         const casadi::SX &reference_acceleration_expression);
};

struct Geometry {
  casadi::SX h;

  explicit Geometry(const casadi::SX &geometry);
};

struct Lagrangian {
  casadi::SX expression;
  casadi::SX metric;
  casadi::SX force;
  casadi::SX hamiltonian;

  Lagrangian(const casadi::SX &lagrangian, const casadi::SX &x, const casadi::SX &xdot);
};

struct WeightedGeometry {
  casadi::SX metric;
  casadi::SX force;
  casadi::SX energy_metric;
  casadi::SX energy_force;

  WeightedGeometry(const Geometry &geometry, const Lagrangian &lagrangian);
  WeightedGeometry(const casadi::SX &metric_expression, const casadi::SX &force_expression,
                   const casadi::SX &energy_metric_expression,
                   const casadi::SX &energy_force_expression);
};

[[nodiscard]] WeightedGeometry pullback(const WeightedGeometry &geometry,
                                        const DifferentialMap &map, const casadi::SX &task_position,
                                        const casadi::SX &task_velocity);

[[nodiscard]] WeightedGeometry dynamicPullback(const WeightedGeometry &geometry,
                                               const DynamicDifferentialMap &map,
                                               const casadi::SX &task_position,
                                               const casadi::SX &task_velocity);

[[nodiscard]] WeightedGeometry energize(const Geometry &geometry, const Lagrangian &lagrangian,
                                        const casadi::SX &velocity,
                                        double epsilon = kFabricEpsilon);

[[nodiscard]] casadi::SX computeAlpha(const WeightedGeometry &geometry,
                                      const casadi::SX &relative_velocity,
                                      double epsilon = kFabricEpsilon);

}  // namespace motion
