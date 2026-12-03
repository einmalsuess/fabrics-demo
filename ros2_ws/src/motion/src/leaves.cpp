#include "motion/leaves.hpp"

#include <cmath>

#include "motion/errors.hpp"

namespace motion {
namespace {

casadi::SX substitute_state(const casadi::SX &expression, const casadi::SX &x,
                            const casadi::SX &xdot, const casadi::SX &task_position,
                            const casadi::SX &task_velocity) {
  return casadi::SX::substitute(casadi::SX::substitute(expression, x, task_position), xdot,
                                task_velocity);
}

WeightedGeometry bind_weighted(const WeightedGeometry &weighted, const casadi::SX &x,
                               const casadi::SX &xdot, const casadi::SX &task_position,
                               const casadi::SX &task_velocity) {
  return {substitute_state(weighted.metric, x, xdot, task_position, task_velocity),
          substitute_state(weighted.force, x, xdot, task_position, task_velocity),
          substitute_state(weighted.energy_metric, x, xdot, task_position, task_velocity),
          substitute_state(weighted.energy_force, x, xdot, task_position, task_velocity)};
}

LeafTerms bind_terms(const LeafTerms &terms, const casadi::SX &x, const casadi::SX &xdot,
                     const casadi::SX &task_position, const casadi::SX &task_velocity) {
  return {substitute_state(terms.geometry, x, xdot, task_position, task_velocity),
          substitute_state(terms.metric, x, xdot, task_position, task_velocity),
          substitute_state(terms.force, x, xdot, task_position, task_velocity),
          bind_weighted(terms.weighted, x, xdot, task_position, task_velocity)};
}

casadi::SX approaching_selector(const casadi::SX &velocity) {
  return -0.5 * (sign(velocity) - 1.0);
}

void require_scalar(const casadi::SX &value, const char *name) {
  if (value.numel() != 1) {
    throw FabricConfigurationError(std::string(name) + " must be scalar");
  }
}

void require_vector3(const casadi::SX &value, const char *name) {
  if (value.size1() != 3 || value.size2() != 1) {
    throw FabricConfigurationError(std::string(name) + " must have shape 3x1");
  }
}

}  // namespace

void LeafParameters::validate() const {
  if (!std::isfinite(collision_finsler_gain) || collision_finsler_gain <= 0.0 ||
      !std::isfinite(attractor_potential_gain) || attractor_potential_gain <= 0.0 ||
      !std::isfinite(damper_beta_gain) || damper_beta_gain <= 0.0 || !std::isfinite(goal_epsilon) ||
      goal_epsilon <= 0.0) {
    throw FabricConfigurationError("leaf parameters must be finite and positive");
  }
}

LeafTerms makeAttractorTerms(const casadi::SX &task_position, const casadi::SX &task_velocity,
                             const casadi::SX &weight, const LeafParameters &parameters) {
  parameters.validate();
  if (task_position.size2() != 1 || task_position.size1() == 0 ||
      task_position.size1() != task_velocity.size1() || task_velocity.size2() != 1) {
    throw FabricConfigurationError("attractor position and velocity shapes must match");
  }
  require_scalar(weight, "attractor weight");
  const casadi::SX norm = sqrt(casadi::SX::dot(task_position, task_position));
  const casadi::SX potential =
      weight * parameters.attractor_potential_gain * (norm + 0.1 * log(1.0 + exp(-20.0 * norm)));
  const casadi::SX geometry_expression = casadi::SX::gradient(potential, task_position);
  const casadi::SX scalar_metric = 1.7 * exp(-pow(0.75 * norm, 2)) + 0.3;
  const casadi::SX metric_expression = scalar_metric * casadi::SX::eye(task_position.size1());
  const casadi::SX lagrangian_expression =
      casadi::SX::dot(task_velocity, casadi::SX::mtimes(metric_expression, task_velocity));
  const Geometry geometry(geometry_expression);
  const Lagrangian lagrangian(lagrangian_expression, task_position, task_velocity);
  return {geometry.h, lagrangian.metric, lagrangian.force, WeightedGeometry(geometry, lagrangian)};
}

LeafTerms makeCollisionTerms(const casadi::SX &task_position, const casadi::SX &task_velocity,
                             double finsler_gain) {
  require_scalar(task_position, "collision task position");
  require_scalar(task_velocity, "collision task velocity");
  if (!std::isfinite(finsler_gain) || finsler_gain <= 0.0) {
    throw FabricConfigurationError("collision Finsler gain must be finite and positive");
  }
  const casadi::SX geometry_expression =
      -0.5 / pow(task_position, 5) * approaching_selector(task_velocity) * pow(task_velocity, 2);
  const casadi::SX lagrangian_expression =
      finsler_gain / pow(task_position, 2) * pow(task_velocity, 2);
  const Geometry geometry(geometry_expression);
  const Lagrangian lagrangian(lagrangian_expression, task_position, task_velocity);
  return {geometry.h, lagrangian.metric, lagrangian.force, WeightedGeometry(geometry, lagrangian)};
}

LeafTerms makePlaneTerms(const casadi::SX &task_position, const casadi::SX &task_velocity) {
  require_scalar(task_position, "plane task position");
  require_scalar(task_velocity, "plane task velocity");
  const casadi::SX geometry_expression =
      -0.5 / pow(task_position, 5) * approaching_selector(task_velocity) * pow(task_velocity, 2);
  const casadi::SX lagrangian_expression = 0.1 / task_position * pow(task_velocity, 2);
  const Geometry geometry(geometry_expression);
  const Lagrangian lagrangian(lagrangian_expression, task_position, task_velocity);
  return {geometry.h, lagrangian.metric, lagrangian.force, WeightedGeometry(geometry, lagrangian)};
}

LeafTerms makeJointLimitTerms(const casadi::SX &task_position, const casadi::SX &task_velocity) {
  require_scalar(task_position, "joint-limit task position");
  require_scalar(task_velocity, "joint-limit task velocity");
  const casadi::SX geometry_expression = -0.1 / task_position * pow(task_velocity, 2);
  const casadi::SX lagrangian_expression =
      0.1 / task_position * approaching_selector(task_velocity) * pow(task_velocity, 2);
  const Geometry geometry(geometry_expression);
  const Lagrangian lagrangian(lagrangian_expression, task_position, task_velocity);
  return {geometry.h, lagrangian.metric, lagrangian.force, WeightedGeometry(geometry, lagrangian)};
}

FabricLeaf makeDynamicAttractorLeaf(const casadi::SX &q, const casadi::SX &qdot,
                                    const casadi::SX &link_position, const casadi::SX &reference,
                                    const casadi::SX &reference_velocity,
                                    const casadi::SX &reference_acceleration,
                                    const casadi::SX &weight, const LeafParameters &parameters) {
  require_vector3(link_position, "attractor link position");
  const casadi::SX x = casadi::SX::sym("attractor_x", 3);
  const casadi::SX xdot = casadi::SX::sym("attractor_xdot", 3);
  const casadi::SX link_x = casadi::SX::sym("attractor_link_x", 3);
  const casadi::SX link_xdot = casadi::SX::sym("attractor_link_xdot", 3);
  const LeafTerms local = makeAttractorTerms(x, xdot, weight, parameters);
  const DynamicDifferentialMap dynamic_map(link_x, link_xdot, reference, reference_velocity,
                                           reference_acceleration);
  const DifferentialMap forward_map(link_position, q, qdot);
  const casadi::SX task_position = link_position - reference;
  const casadi::SX task_velocity = forward_map.velocity - reference_velocity;
  const WeightedGeometry dynamic = dynamicPullback(local.weighted, dynamic_map, x, xdot);
  const WeightedGeometry contribution = pullback(dynamic, forward_map, link_x, link_xdot);
  return {task_position, task_velocity, bind_terms(local, x, xdot, task_position, task_velocity),
          contribution};
}

FabricLeaf makeDynamicSphereLeaf(const casadi::SX &q, const casadi::SX &qdot,
                                 const casadi::SX &link_position, const casadi::SX &obstacle_center,
                                 const casadi::SX &obstacle_velocity,
                                 const casadi::SX &obstacle_acceleration,
                                 const casadi::SX &obstacle_radius, const casadi::SX &body_radius,
                                 const LeafParameters &parameters) {
  parameters.validate();
  require_vector3(link_position, "sphere link position");
  require_vector3(obstacle_center, "obstacle center");
  require_vector3(obstacle_velocity, "obstacle velocity");
  require_vector3(obstacle_acceleration, "obstacle acceleration");
  require_scalar(obstacle_radius, "obstacle radius");
  require_scalar(body_radius, "body radius");

  const casadi::SX x = casadi::SX::sym("sphere_x");
  const casadi::SX xdot = casadi::SX::sym("sphere_xdot");
  const casadi::SX relative_x = casadi::SX::sym("sphere_relative_x", 3);
  const casadi::SX relative_xdot = casadi::SX::sym("sphere_relative_xdot", 3);
  const casadi::SX link_x = casadi::SX::sym("sphere_link_x", 3);
  const casadi::SX link_xdot = casadi::SX::sym("sphere_link_xdot", 3);
  const LeafTerms local = makeCollisionTerms(x, xdot, parameters.collision_finsler_gain);
  const casadi::SX radius_sum = obstacle_radius + body_radius;
  const casadi::SX normalized_distance =
      sqrt(casadi::SX::dot(relative_x, relative_x)) / radius_sum - 1.0;
  const DifferentialMap geometry_map(normalized_distance, relative_x, relative_xdot);
  const DynamicDifferentialMap dynamic_map(link_x, link_xdot, obstacle_center, obstacle_velocity,
                                           obstacle_acceleration);
  const DifferentialMap forward_map(link_position, q, qdot);
  const WeightedGeometry relative = pullback(local.weighted, geometry_map, x, xdot);
  const WeightedGeometry dynamic =
      dynamicPullback(relative, dynamic_map, relative_x, relative_xdot);
  const WeightedGeometry contribution = pullback(dynamic, forward_map, link_x, link_xdot);
  const casadi::SX relative_position = link_position - obstacle_center;
  const casadi::SX relative_velocity = forward_map.velocity - obstacle_velocity;
  const casadi::SX task_position =
      casadi::SX::substitute(normalized_distance, relative_x, relative_position);
  const casadi::SX task_velocity = substitute_state(
      geometry_map.velocity, relative_x, relative_xdot, relative_position, relative_velocity);
  return {task_position, task_velocity, bind_terms(local, x, xdot, task_position, task_velocity),
          contribution};
}

FabricLeaf makePlaneLeaf(const casadi::SX &q, const casadi::SX &qdot,
                         const casadi::SX &link_position, const casadi::SX &plane,
                         const casadi::SX &body_radius) {
  require_vector3(link_position, "plane link position");
  if (plane.size1() != 4 || plane.size2() != 1) {
    throw FabricConfigurationError("plane must have shape 4x1");
  }
  require_scalar(body_radius, "plane body radius");
  const casadi::SX x = casadi::SX::sym("plane_x");
  const casadi::SX xdot = casadi::SX::sym("plane_xdot");
  const casadi::SX normal = plane(casadi::Slice(0, 3));
  const casadi::SX distance = fabs(casadi::SX::dot(normal, link_position) + plane(3)) /
                                  sqrt(casadi::SX::dot(normal, normal)) -
                              body_radius;
  const DifferentialMap map(distance, q, qdot);
  const LeafTerms local = makePlaneTerms(x, xdot);
  return {distance, map.velocity, bind_terms(local, x, xdot, distance, map.velocity),
          pullback(local.weighted, map, x, xdot)};
}

FabricLeaf makeJointLimitLeaf(const casadi::SX &q, const casadi::SX &qdot, std::size_t joint_index,
                              double limit, JointLimitSide side) {
  if (q.size2() != 1 || qdot.size1() != q.size1() || qdot.size2() != 1 ||
      joint_index >= static_cast<std::size_t>(q.size1()) || !std::isfinite(limit)) {
    throw FabricConfigurationError("invalid joint-limit leaf inputs");
  }
  const casadi::SX distance = side == JointLimitSide::kLower
                                  ? q(static_cast<casadi_int>(joint_index)) - limit
                                  : limit - q(static_cast<casadi_int>(joint_index));
  const DifferentialMap map(distance, q, qdot);
  const casadi::SX x = casadi::SX::sym("limit_x");
  const casadi::SX xdot = casadi::SX::sym("limit_xdot");
  const LeafTerms local = makeJointLimitTerms(x, xdot);
  return {distance, map.velocity, bind_terms(local, x, xdot, distance, map.velocity),
          pullback(local.weighted, map, x, xdot)};
}

casadi::SX damperBeta(const casadi::SX &relative_position, const casadi::SX &acceleration_execution,
                      const casadi::SX &acceleration_leaf, const LeafParameters &parameters) {
  parameters.validate();
  if (relative_position.size2() != 1 || relative_position.size1() == 0) {
    throw FabricConfigurationError("damper relative position must be a column vector");
  }
  require_scalar(acceleration_execution, "execution acceleration");
  require_scalar(acceleration_leaf, "leaf acceleration");
  const casadi::SX norm = sqrt(casadi::SX::dot(relative_position, relative_position));
  return 0.5 * (tanh(-0.5 * (norm - parameters.goal_epsilon)) + 1.0) * parameters.damper_beta_gain +
         0.01 + fmax(0.0, acceleration_execution - acceleration_leaf);
}

}  // namespace motion
