#include "motion/differential_geometry.hpp"

#include <string>

#include "motion/errors.hpp"

namespace motion {
namespace {

void require_column(const casadi::SX &value, const char *name) {
  if (value.size2() != 1 || value.size1() == 0) {
    throw FabricConfigurationError(std::string(name) + " must be a non-empty column vector");
  }
}

void require_same_shape(const casadi::SX &left, const casadi::SX &right, const char *names) {
  if (left.size1() != right.size1() || left.size2() != right.size2()) {
    throw FabricConfigurationError(std::string(names) + " must have matching shapes");
  }
}

casadi::SX substitute_state(const casadi::SX &expression, const casadi::SX &x,
                            const casadi::SX &xdot, const casadi::SX &phi,
                            const casadi::SX &velocity) {
  return casadi::SX::substitute(casadi::SX::substitute(expression, x, phi), xdot, velocity);
}

}  // namespace

DifferentialMap::DifferentialMap(const casadi::SX &phi_expression, const casadi::SX &q,
                                 const casadi::SX &qdot, double jdot_sign)
    : phi(phi_expression) {
  require_column(phi, "phi");
  require_column(q, "q");
  require_column(qdot, "qdot");
  require_same_shape(q, qdot, "q and qdot");
  jacobian = casadi::SX::jacobian(phi, q);
  velocity = casadi::SX::mtimes(jacobian, qdot);
  jacobian_dot = jdot_sign * casadi::SX::jacobian(velocity, q);
  jdot_qdot = casadi::SX::mtimes(jacobian_dot, qdot);
}

DynamicDifferentialMap::DynamicDifferentialMap(const casadi::SX &q, const casadi::SX &qdot,
                                               const casadi::SX &reference,
                                               const casadi::SX &reference_velocity,
                                               const casadi::SX &reference_acceleration_expression)
    : phi(q - reference),
      velocity(qdot - reference_velocity),
      reference_acceleration(reference_acceleration_expression) {
  require_column(q, "q");
  require_same_shape(q, qdot, "q and qdot");
  require_same_shape(q, reference, "q and reference");
  require_same_shape(q, reference_velocity, "q and reference velocity");
  require_same_shape(q, reference_acceleration, "q and reference acceleration");
}

Geometry::Geometry(const casadi::SX &geometry) : h(geometry) { require_column(h, "geometry"); }

Lagrangian::Lagrangian(const casadi::SX &lagrangian, const casadi::SX &x, const casadi::SX &xdot)
    : expression(lagrangian) {
  require_column(x, "x");
  require_same_shape(x, xdot, "x and xdot");
  if (expression.numel() != 1) {
    throw FabricConfigurationError("Lagrangian expression must be scalar");
  }
  const casadi::SX momentum = casadi::SX::gradient(expression, xdot);
  const casadi::SX position_gradient = casadi::SX::gradient(expression, x);
  const casadi::SX mixed = casadi::SX::jacobian(position_gradient, xdot);
  metric = casadi::SX::jacobian(momentum, xdot);
  force = casadi::SX::mtimes(mixed.T(), xdot) - position_gradient;
  hamiltonian = casadi::SX::dot(momentum, xdot) - expression;
}

WeightedGeometry::WeightedGeometry(const Geometry &geometry, const Lagrangian &lagrangian)
    : metric(lagrangian.metric),
      force(casadi::SX::mtimes(lagrangian.metric, geometry.h)),
      energy_metric(lagrangian.metric),
      energy_force(lagrangian.force) {
  require_same_shape(force, geometry.h, "weighted force and geometry");
}

WeightedGeometry::WeightedGeometry(const casadi::SX &metric_expression,
                                   const casadi::SX &force_expression,
                                   const casadi::SX &energy_metric_expression,
                                   const casadi::SX &energy_force_expression)
    : metric(metric_expression),
      force(force_expression),
      energy_metric(energy_metric_expression),
      energy_force(energy_force_expression) {}

WeightedGeometry pullback(const WeightedGeometry &geometry, const DifferentialMap &map,
                          const casadi::SX &task_position, const casadi::SX &task_velocity) {
  const casadi::SX transpose = map.jacobian.T();
  const casadi::SX pulled_metric =
      casadi::SX::mtimes(transpose, casadi::SX::mtimes(geometry.metric, map.jacobian));
  const casadi::SX pulled_force = casadi::SX::mtimes(
      transpose, casadi::SX::mtimes(geometry.metric, map.jdot_qdot) + geometry.force);
  const casadi::SX pulled_energy_metric =
      casadi::SX::mtimes(transpose, casadi::SX::mtimes(geometry.energy_metric, map.jacobian));
  const casadi::SX pulled_energy_force = casadi::SX::mtimes(
      transpose, casadi::SX::mtimes(geometry.energy_metric, map.jdot_qdot) + geometry.energy_force);
  return {
      substitute_state(pulled_metric, task_position, task_velocity, map.phi, map.velocity),
      substitute_state(pulled_force, task_position, task_velocity, map.phi, map.velocity),
      substitute_state(pulled_energy_metric, task_position, task_velocity, map.phi, map.velocity),
      substitute_state(pulled_energy_force, task_position, task_velocity, map.phi, map.velocity)};
}

WeightedGeometry dynamicPullback(const WeightedGeometry &geometry,
                                 const DynamicDifferentialMap &map, const casadi::SX &task_position,
                                 const casadi::SX &task_velocity) {
  const casadi::SX shifted_force =
      geometry.force - casadi::SX::mtimes(geometry.metric, map.reference_acceleration);
  const casadi::SX shifted_energy_force =
      geometry.energy_force -
      casadi::SX::mtimes(geometry.energy_metric, map.reference_acceleration);
  return {
      substitute_state(geometry.metric, task_position, task_velocity, map.phi, map.velocity),
      substitute_state(shifted_force, task_position, task_velocity, map.phi, map.velocity),
      substitute_state(geometry.energy_metric, task_position, task_velocity, map.phi, map.velocity),
      substitute_state(shifted_energy_force, task_position, task_velocity, map.phi, map.velocity)};
}

WeightedGeometry energize(const Geometry &geometry, const Lagrangian &lagrangian,
                          const casadi::SX &velocity, double epsilon) {
  if (epsilon <= 0.0) {
    throw FabricConfigurationError("energization epsilon must be positive");
  }
  require_column(velocity, "velocity");
  const casadi::SX denominator =
      epsilon + casadi::SX::dot(velocity, casadi::SX::mtimes(lagrangian.metric, velocity));
  const casadi::SX outer = casadi::SX::mtimes(velocity, velocity.T()) / denominator;
  const casadi::SX projection =
      casadi::SX::eye(velocity.size1()) - casadi::SX::mtimes(lagrangian.metric, outer);
  const casadi::SX weighted_force = casadi::SX::mtimes(lagrangian.metric, geometry.h);
  const casadi::SX energized_force =
      lagrangian.force + casadi::SX::mtimes(projection, weighted_force - lagrangian.force);
  return {lagrangian.metric, energized_force, lagrangian.metric, lagrangian.force};
}

casadi::SX computeAlpha(const WeightedGeometry &geometry, const casadi::SX &relative_velocity,
                        double epsilon) {
  if (epsilon <= 0.0) {
    throw FabricConfigurationError("alpha epsilon must be positive");
  }
  require_column(relative_velocity, "relative velocity");
  const casadi::SX denominator =
      epsilon + casadi::SX::dot(relative_velocity,
                                casadi::SX::mtimes(geometry.energy_metric, relative_velocity));
  return -casadi::SX::dot(relative_velocity, geometry.force - geometry.energy_force) / denominator;
}

}  // namespace motion
