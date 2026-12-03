#include "motion/planner.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include "motion/errors.hpp"

namespace motion {
namespace {

WeightedGeometry add(const WeightedGeometry &left, const WeightedGeometry &right) {
  return {left.metric + right.metric, left.force + right.force,
          left.energy_metric + right.energy_metric, left.energy_force + right.energy_force};
}

casadi::SX position(const PandaKinematics &kinematics, const casadi::SX &q,
                    const std::string &frame) {
  return kinematics.transform(q, frame)(casadi::Slice(0, 3), 3);
}

casadi::SX pseudo_inverse(const casadi::SX &matrix) { return casadi::SX::pinv(matrix); }

casadi::DM dm_vector(const double *begin, std::size_t size) {
  return casadi::DM(std::vector<double>(begin, begin + size));
}

}  // namespace

FabricPlanner::FabricPlanner(PlannerConfig config, LeafParameters leaf_parameters)
    : config_(std::move(config)), leaf_parameters_(leaf_parameters) {
  config_.validate();
  leaf_parameters_.validate();
  if (config_.collision_links !=
      std::vector<std::string>({"panda_link3", "panda_link4", "panda_link5", "panda_link6",
                                "panda_link7", "panda_link9"})) {
    throw FabricConfigurationError(
        "native planner requires the configured six-link Panda collision signature");
  }
  evaluation_ = build_graph();
}

casadi::Function FabricPlanner::build_graph() const {
  const casadi::SX q = casadi::SX::sym("q", 7);
  const casadi::SX qdot = casadi::SX::sym("qdot", 7);
  const casadi::SX goal_position = casadi::SX::sym("goal_position", 3);
  const casadi::SX goal_velocity = casadi::SX::sym("goal_velocity", 3);
  const casadi::SX goal_acceleration = casadi::SX::sym("goal_acceleration", 3);
  const casadi::SX position_weight = casadi::SX::sym("position_weight");
  const casadi::SX orientation_weight = casadi::SX::sym("orientation_weight");
  const casadi::SX obstacle_centers = casadi::SX::sym("obstacle_centers", 3, 6);
  const casadi::SX obstacle_velocities = casadi::SX::sym("obstacle_velocities", 3, 6);
  const casadi::SX obstacle_accelerations = casadi::SX::sym("obstacle_accelerations", 3, 6);
  const casadi::SX obstacle_radii = casadi::SX::sym("obstacle_radii", 6);
  const casadi::SX table_offset = casadi::SX::sym("table_offset");
  const casadi::SX hand_table_offset = casadi::SX::sym("hand_table_offset");
  const casadi::SX hand_radius = casadi::SX::sym("hand_radius");

  const casadi::SX base_metric = 0.2 * casadi::SX::eye(7);
  WeightedGeometry geometry(base_metric, casadi::SX::zeros(7, 1), base_metric,
                            casadi::SX::zeros(7, 1));

  casadi::SX table_plane = casadi::SX::zeros(4, 1);
  table_plane(2) = 1.0;
  table_plane(3) = table_offset;
  for (const auto &link : config_.collision_links) {
    if (link == "panda_link9") continue;
    geometry = add(geometry, makePlaneLeaf(q, qdot, position(kinematics_, q, link), table_plane,
                                           casadi::SX(config_.body_radius))
                                 .contribution);
  }
  casadi::SX hand_plane = casadi::SX::zeros(4, 1);
  hand_plane(2) = 1.0;
  hand_plane(3) = hand_table_offset;
  geometry = add(geometry, makePlaneLeaf(q, qdot, position(kinematics_, q, "panda_link9"),
                                         hand_plane, casadi::SX(config_.table_hand_radius))
                               .contribution);

  for (const auto &link : config_.collision_links) {
    const casadi::SX body_radius =
        link == "panda_link9" ? hand_radius : casadi::SX(config_.body_radius);
    const casadi::SX link_position = position(kinematics_, q, link);
    for (casadi_int slot = 0; slot < 6; ++slot) {
      geometry = add(geometry, makeDynamicSphereLeaf(
                                   q, qdot, link_position, obstacle_centers(casadi::Slice(), slot),
                                   obstacle_velocities(casadi::Slice(), slot),
                                   obstacle_accelerations(casadi::Slice(), slot),
                                   obstacle_radii(slot), body_radius, leaf_parameters_)
                                   .contribution);
    }
  }
  for (std::size_t joint = 0; joint < 7; ++joint) {
    geometry = add(geometry, makeJointLimitLeaf(q, qdot, joint, config_.joint_limits(joint, 0),
                                                JointLimitSide::kLower)
                                 .contribution);
    geometry = add(geometry, makeJointLimitLeaf(q, qdot, joint, config_.joint_limits(joint, 1),
                                                JointLimitSide::kUpper)
                                 .contribution);
  }

  const casadi::SX grasp = position(kinematics_, q, "panda_grasp");
  const FabricLeaf primary =
      makeDynamicAttractorLeaf(q, qdot, grasp, goal_position, goal_velocity, goal_acceleration,
                               position_weight, leaf_parameters_);
  WeightedGeometry forced = add(geometry, primary.contribution);

  const casadi::SX link7 = position(kinematics_, q, "panda_link7");
  casadi::SX desired_orientation = casadi::SX::zeros(3, 1);
  desired_orientation(2) = -0.212;
  const FabricLeaf secondary =
      makeDynamicAttractorLeaf(q, qdot, grasp - link7, desired_orientation, casadi::SX::zeros(3, 1),
                               casadi::SX::zeros(3, 1), orientation_weight, leaf_parameters_);
  forced = add(forced, secondary.contribution);

  // Use the first obstacle slot and the link-9 Jacobian for geometry-relative velocity.
  const casadi::SX link9_jacobian =
      casadi::SX::jacobian(position(kinematics_, q, "panda_link9"), q);
  const casadi::SX obstacle_reference_velocity = obstacle_velocities(casadi::Slice(), 0);
  const casadi::SX geometry_relative_velocity =
      qdot -
      casadi::SX::mtimes(link9_jacobian.T(),
                         casadi::SX::solve(casadi::SX::mtimes(link9_jacobian, link9_jacobian.T()) +
                                               kFabricEpsilon * casadi::SX::eye(3),
                                           obstacle_reference_velocity));
  const casadi::SX alpha_geometry = computeAlpha(geometry, geometry_relative_velocity);

  const casadi::SX speed_denominator = kFabricEpsilon + 2.0 * casadi::SX::dot(qdot, qdot);
  const casadi::SX geometry_acceleration = casadi::SX::mtimes(
      pseudo_inverse(geometry.metric + kFabricEpsilon * casadi::SX::eye(7)), geometry.force);
  const casadi::SX forced_geometry_acceleration = casadi::SX::mtimes(
      pseudo_inverse(forced.metric + kFabricEpsilon * casadi::SX::eye(7)), forced.force);
  const casadi::SX alpha_execution =
      -2.0 * casadi::SX::dot(qdot, geometry_acceleration) / speed_denominator;
  const casadi::SX alpha_forced_speed =
      -2.0 * casadi::SX::dot(qdot, forced_geometry_acceleration) / speed_denominator;
  const casadi::SX eta = 0.5 * (tanh(-0.45 * casadi::SX::dot(qdot, qdot) - 0.5) + 1.0);
  const casadi::SX acceleration_execution =
      eta * alpha_execution + (1.0 - eta) * alpha_forced_speed;
  // The damper uses the absolute grasp position.
  const casadi::SX beta =
      damperBeta(grasp, -acceleration_execution, -alpha_geometry, leaf_parameters_);
  const casadi::SX inverse_forced =
      pseudo_inverse(forced.metric + kFabricEpsilon * casadi::SX::eye(7));
  const casadi::SX target_velocity =
      casadi::SX::mtimes(casadi::SX::jacobian(grasp, q).T(), goal_velocity);
  const casadi::SX forced_acceleration = -casadi::SX::mtimes(inverse_forced, forced.force);
  const casadi::SX acceleration =
      forced_acceleration - (acceleration_execution + beta) *
                                (qdot - casadi::SX::mtimes(inverse_forced, target_velocity));
  const casadi::SX action = qdot + config_.time_step * acceleration;
  return casadi::Function(
      "native_dynamic_fabrics",
      {q, qdot, goal_position, goal_velocity, goal_acceleration, position_weight,
       orientation_weight, obstacle_centers, obstacle_velocities, obstacle_accelerations,
       obstacle_radii, table_offset, hand_table_offset, hand_radius},
      {action});
}

PlannerOutput FabricPlanner::compute(const PlannerInput &input) {
  if (!input.finite()) {
    throw FabricEvaluationError("planner input must contain finite, valid values");
  }
  const auto slots = slot_assigner_.assign(input.obstacles);
  double minimum_link_height = std::numeric_limits<double>::infinity();
  for (const auto &link : config_.collision_links) {
    if (link != "panda_link9") {
      minimum_link_height =
          std::min(minimum_link_height, kinematics_.transform(input.q, link)(2, 3));
    }
  }
  if (minimum_link_height < 0.25) {
    table_guard_active_ = true;
  } else if (minimum_link_height > 0.30) {
    table_guard_active_ = false;
  }
  const bool table_protection = input.table_protection || table_guard_active_;
  const bool hand_table_protection = kinematics_.transform(input.q, "panda_link9")(2, 3) < 0.12;

  Eigen::Matrix<double, 3, 6> centers;
  Eigen::Matrix<double, 3, 6> velocities;
  Eigen::Matrix<double, 3, 6> accelerations;
  Eigen::Matrix<double, 6, 1> radii;
  for (std::size_t slot = 0; slot < slots.size(); ++slot) {
    centers.col(slot) = slots[slot].center;
    velocities.col(slot) = slots[slot].velocity;
    accelerations.col(slot) = slots[slot].acceleration;
    radii(slot) = slots[slot].radius + config_.minimum_clearance + config_.dynamic_obstacle_buffer;
  }

  try {
    const std::vector<casadi::DM> arguments{
        dm_vector(input.q.data(), 7),
        dm_vector(input.qdot.data(), 7),
        dm_vector(input.reference.position.data(), 3),
        dm_vector(input.reference.velocity.data(), 3),
        dm_vector(input.reference.acceleration.data(), 3),
        casadi::DM(input.reference.position_weight),
        casadi::DM(input.reference.orientation_weight),
        casadi::DM::reshape(casadi::DM(std::vector<double>(centers.data(), centers.data() + 18)), 3,
                            6),
        casadi::DM::reshape(
            casadi::DM(std::vector<double>(velocities.data(), velocities.data() + 18)), 3, 6),
        casadi::DM::reshape(
            casadi::DM(std::vector<double>(accelerations.data(), accelerations.data() + 18)), 3, 6),
        dm_vector(radii.data(), 6),
        casadi::DM(table_protection ? 0.0 : 100.0),
        casadi::DM(hand_table_protection ? 0.0 : 100.0),
        casadi::DM(input.payload_attached ? config_.payload_hand_radius : config_.hand_radius)};
    const casadi::DM action = evaluation_(arguments).front();
    PlannerOutput output;
    for (int joint = 0; joint < 7; ++joint) output.velocity(joint) = double(action(joint));
    const double magnitude = output.velocity.norm();
    if (magnitude < kFabricEpsilon || magnitude > 1.0 / kFabricEpsilon) {
      output.velocity.setZero();
    }
    if (!output.finite()) {
      throw FabricEvaluationError("Dynamic Fabrics output must be seven finite velocities");
    }
    output.velocity =
        output.velocity.cwiseMax(-config_.velocity_limits).cwiseMin(config_.velocity_limits);
    output.table_guard_active = table_guard_active_;
    return output;
  } catch (const FabricEvaluationError &) {
    throw;
  } catch (const std::exception &error) {
    throw FabricEvaluationError(std::string("Dynamic Fabrics evaluation failed: ") + error.what());
  }
}

void FabricPlanner::reset() noexcept {
  slot_assigner_.reset();
  table_guard_active_ = false;
}

}  // namespace motion
