#include <gtest/gtest.h>

#include <casadi/casadi.hpp>
#include <cmath>
#include <vector>

#include "motion/differential_geometry.hpp"

namespace motion {
namespace {

casadi::DM evaluate(const casadi::SX &expression, const std::vector<casadi::SX> &inputs,
                    const std::vector<casadi::DM> &values) {
  return casadi::Function("evaluate_test_expression", inputs, {expression})(values).front();
}

double scalar(const casadi::DM &value) { return static_cast<double>(value); }

TEST(DifferentialGeometry, DifferentialMapUsesPhysicalCurvatureConvention) {
  const casadi::SX q = casadi::SX::sym("q", 2);
  const casadi::SX qdot = casadi::SX::sym("qdot", 2);
  const casadi::SX phi = casadi::SX::vertcat({q(0) * q(0) + q(1), sin(q(1))});
  const DifferentialMap map(phi, q, qdot);
  const std::vector<casadi::DM> values{{2.0, 0.5}, {0.3, -0.2}};

  const casadi::DM mapped = evaluate(map.phi, {q, qdot}, values);
  const casadi::DM jacobian = evaluate(map.jacobian, {q, qdot}, values);
  const casadi::DM velocity = evaluate(map.velocity, {q, qdot}, values);
  const casadi::DM curvature = evaluate(map.jdot_qdot, {q, qdot}, values);

  EXPECT_NEAR(scalar(mapped(0)), 4.5, 1e-12);
  EXPECT_NEAR(scalar(mapped(1)), std::sin(0.5), 1e-12);
  EXPECT_NEAR(scalar(jacobian(0, 0)), 4.0, 1e-12);
  EXPECT_NEAR(scalar(jacobian(0, 1)), 1.0, 1e-12);
  EXPECT_NEAR(scalar(velocity(0)), 1.0, 1e-12);
  EXPECT_NEAR(scalar(velocity(1)), -0.2 * std::cos(0.5), 1e-12);
  EXPECT_NEAR(scalar(curvature(0)), 0.18, 1e-12);
  EXPECT_NEAR(scalar(curvature(1)), -0.04 * std::sin(0.5), 1e-12);
}

TEST(DifferentialGeometry, LagrangianMatchesFrozenSphereLeaf) {
  const casadi::SX x = casadi::SX::sym("x");
  const casadi::SX xdot = casadi::SX::sym("xdot");
  const Lagrangian lagrangian(0.5 / (x * x) * xdot * xdot, x, xdot);
  const std::vector<casadi::DM> values{{0.12}, {-0.18}};

  const casadi::DM metric = evaluate(lagrangian.metric, {x, xdot}, values);
  const casadi::DM force = evaluate(lagrangian.force, {x, xdot}, values);
  EXPECT_EQ(metric.size1(), 1);
  EXPECT_EQ(metric.size2(), 1);
  EXPECT_NEAR(scalar(metric), 69.44444444444444, 1e-11);
  EXPECT_NEAR(scalar(force), -18.749999999999993, 1e-11);
}

TEST(DifferentialGeometry, PullbackPreservesOrderAndCurvatureSign) {
  const casadi::SX q = casadi::SX::sym("q", 2);
  const casadi::SX qdot = casadi::SX::sym("qdot", 2);
  const casadi::SX x = casadi::SX::sym("x");
  const casadi::SX xdot = casadi::SX::sym("xdot");
  const DifferentialMap map(q(0) * q(0) + q(1), q, qdot);
  const WeightedGeometry task(casadi::SX(2.0), 3.0 * x + 4.0 * xdot, casadi::SX(2.0),
                              casadi::SX(0.0));
  const WeightedGeometry pulled = pullback(task, map, x, xdot);
  const std::vector<casadi::DM> values{{0.2, -0.1}, {0.3, 0.05}};

  const casadi::DM metric = evaluate(pulled.metric, {q, qdot}, values);
  const casadi::DM force = evaluate(pulled.force, {q, qdot}, values);
  EXPECT_NEAR(scalar(metric(0, 0)), 0.32, 1e-12);
  EXPECT_NEAR(scalar(metric(0, 1)), 0.8, 1e-12);
  EXPECT_NEAR(scalar(metric(1, 0)), 0.8, 1e-12);
  EXPECT_NEAR(scalar(metric(1, 1)), 2.0, 1e-12);
  EXPECT_NEAR(scalar(metric(0, 1) - metric(1, 0)), 0.0, 1e-12);
  EXPECT_NEAR(scalar(force(0)), 0.344, 1e-12);
  EXPECT_NEAR(scalar(force(1)), 0.86, 1e-12);
  const casadi::DM energy_force = evaluate(pulled.energy_force, {q, qdot}, values);
  EXPECT_NEAR(scalar(energy_force(0)), 0.144, 1e-12);
  EXPECT_NEAR(scalar(energy_force(1)), 0.36, 1e-12);
}

TEST(DifferentialGeometry, NonlinearPullbackPreservesRequestedTaskAcceleration) {
  const casadi::SX q = casadi::SX::sym("q");
  const casadi::SX qdot = casadi::SX::sym("qdot");
  const casadi::SX x = casadi::SX::sym("x");
  const casadi::SX xdot = casadi::SX::sym("xdot");
  const DifferentialMap map(q * q, q, qdot);
  // M * xddot + f = 0 requests xddot = 1 in task coordinates.
  const WeightedGeometry task(casadi::SX(1.0), casadi::SX(-1.0), casadi::SX(1.0), casadi::SX(0.0));
  const WeightedGeometry pulled = pullback(task, map, x, xdot);
  const casadi::SX qddot = -pulled.force / pulled.metric;
  const casadi::SX physical_xddot = 2.0 * q * qddot + 2.0 * qdot * qdot;

  EXPECT_NEAR(scalar(evaluate(qddot, {q, qdot}, {{1.0}, {1.0}})), -0.5, 1e-12);
  EXPECT_NEAR(scalar(evaluate(physical_xddot, {q, qdot}, {{1.0}, {1.0}})), 1.0, 1e-12);
}

TEST(DifferentialGeometry, DynamicPullbackUsesNegativeReferenceAcceleration) {
  const casadi::SX q = casadi::SX::sym("q");
  const casadi::SX qdot = casadi::SX::sym("qdot");
  const casadi::SX reference = casadi::SX::sym("reference");
  const casadi::SX reference_velocity = casadi::SX::sym("reference_velocity");
  const casadi::SX reference_acceleration = casadi::SX::sym("reference_acceleration");
  const casadi::SX x = casadi::SX::sym("x");
  const casadi::SX xdot = casadi::SX::sym("xdot");
  const DynamicDifferentialMap map(q, qdot, reference, reference_velocity, reference_acceleration);
  const WeightedGeometry task(casadi::SX(2.0), 3.0 * x + 4.0 * xdot, casadi::SX(2.0),
                              casadi::SX(0.0));
  const WeightedGeometry pulled = dynamicPullback(task, map, x, xdot);
  const std::vector<casadi::SX> inputs{q, qdot, reference, reference_velocity,
                                       reference_acceleration};
  const casadi::DM force = evaluate(pulled.force, inputs, {{0.4}, {-0.2}, {0.1}, {0.05}, {0.03}});
  const casadi::DM static_force =
      evaluate(pulled.force, inputs, {{0.4}, {-0.2}, {0.0}, {0.0}, {0.0}});
  EXPECT_NEAR(scalar(force), -0.16, 1e-12);
  EXPECT_NEAR(scalar(static_force), 0.4, 1e-12);
}

TEST(DifferentialGeometry, EnergizeAndAlphaRemainFiniteAtZeroSpeed) {
  const casadi::SX x = casadi::SX::sym("x");
  const casadi::SX xdot = casadi::SX::sym("xdot");
  const Lagrangian lagrangian(0.5 / (x * x) * xdot * xdot, x, xdot);
  const casadi::SX selector = -0.5 * (sign(xdot) - 1.0);
  const Geometry geometry(-0.5 / pow(x, 5) * selector * xdot * xdot);
  const WeightedGeometry weighted(geometry, lagrangian);
  const casadi::SX alpha = computeAlpha(weighted, xdot);
  const WeightedGeometry energized = energize(geometry, lagrangian, xdot);

  const std::vector<casadi::DM> oracle_values{{0.12}, {-0.18}};
  EXPECT_NEAR(scalar(evaluate(alpha, {x, xdot}, oracle_values)), -3615.39654130524, 1e-8);
  const casadi::DM zero_alpha = evaluate(alpha, {x, xdot}, {{0.12}, {0.0}});
  const casadi::DM zero_force = evaluate(energized.force, {x, xdot}, {{0.12}, {0.0}});
  const casadi::DM near_boundary_force = evaluate(energized.force, {x, xdot}, {{1e-5}, {-1e-3}});
  EXPECT_TRUE(std::isfinite(scalar(zero_alpha)));
  EXPECT_TRUE(std::isfinite(scalar(zero_force)));
  EXPECT_TRUE(std::isfinite(scalar(near_boundary_force)));
  EXPECT_DOUBLE_EQ(scalar(zero_alpha), 0.0);
}

}  // namespace
}  // namespace motion
