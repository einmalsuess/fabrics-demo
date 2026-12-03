#include "core/reference.hpp"

#include <algorithm>
#include <cmath>

namespace core {

void InterceptReferenceGenerator::reset() {
  phase_.reset();
  vertical_offset_ = config_.pick.pregrasp_height;
  last_reference_.reset();
  transition_start_.reset();
  transition_elapsed_ = 0.0;
  retreat_xy_.reset();
  release_position_.reset();
}

bool InterceptReferenceGenerator::is_reachable_window(const WorldSnapshot &snapshot) const {
  if (!snapshot.object.valid) return false;
  const Eigen::Vector3d predicted =
      snapshot.object.position + config_.pick.intercept_horizon * snapshot.object.linear_velocity;
  return predicted.z() >= 0.0 && predicted.norm() <= config_.pick.reach_radius;
}

motion::DynamicReference InterceptReferenceGenerator::object_reference(
    const WorldSnapshot &snapshot, double vertical_offset, double orientation_weight,
    double position_weight) const {
  motion::DynamicReference result;
  result.position = snapshot.object.position + Eigen::Vector3d(0.0, 0.0, vertical_offset);
  result.velocity = snapshot.object.linear_velocity;
  result.acceleration = snapshot.object.linear_acceleration;
  result.position_weight = position_weight;
  result.orientation_weight = orientation_weight;
  return result;
}

motion::DynamicReference InterceptReferenceGenerator::smooth(
    motion::DynamicReference raw, bool phase_changed, double dt) {
  if (!last_reference_) {
    last_reference_ = raw;
    return raw;
  }
  if (phase_changed) {
    transition_start_ = last_reference_;
    transition_elapsed_ = 0.0;
  }
  if (!transition_start_) {
    last_reference_ = raw;
    return raw;
  }
  transition_elapsed_ = std::min(kTransitionDuration, transition_elapsed_ + dt);
  const double alpha = transition_elapsed_ / kTransitionDuration;
  const double blend = alpha * alpha * (3.0 - 2.0 * alpha);
  motion::DynamicReference result;
  result.position = (1.0 - blend) * transition_start_->position + blend * raw.position;
  result.velocity = (1.0 - blend) * transition_start_->velocity + blend * raw.velocity;
  result.acceleration = (1.0 - blend) * transition_start_->acceleration + blend * raw.acceleration;
  result.position_weight = raw.position_weight;
  result.orientation_weight = raw.orientation_weight;
  if (transition_elapsed_ >= kTransitionDuration) transition_start_.reset();
  last_reference_ = result;
  return result;
}

motion::DynamicReference InterceptReferenceGenerator::update(
    const WorldSnapshot &snapshot, PickPlacePhase phase, double dt) {
  if (!snapshot.object.valid) throw StateError("invalid object state cannot generate a reference");
  if (!std::isfinite(dt) || dt <= 0.0)
    throw StateError("reference step must be finite and positive");
  const bool changed = !phase_ || *phase_ != phase;
  if (changed) {
    if (phase == PickPlacePhase::kDescend)
      vertical_offset_ = config_.pick.pregrasp_height;
    else if (phase == PickPlacePhase::kCloseGripper && snapshot.end_effector_position)
      vertical_offset_ = std::max(config_.pick.grasp_height, snapshot.end_effector_position->z() -
                                                                 snapshot.object.position.z());
    else if (phase == PickPlacePhase::kRelease && snapshot.end_effector_position)
      release_position_ = snapshot.end_effector_position;
    else if (phase == PickPlacePhase::kRetreat && snapshot.end_effector_position) {
      const Eigen::Vector3d source = release_position_.value_or(*snapshot.end_effector_position);
      retreat_xy_ = source.head<2>();
    }
    phase_ = phase;
  }
  if (phase == PickPlacePhase::kReset || phase == PickPlacePhase::kWaitReachable ||
      phase == PickPlacePhase::kTrackPregrasp || phase == PickPlacePhase::kMatchVelocity)
    return smooth(object_reference(snapshot, config_.pick.pregrasp_height, 0.2,
                                   config_.fabrics.pregrasp_position_weight),
                  changed, dt);
  if (phase == PickPlacePhase::kDescend) {
    const double step = config_.pick.descent_rate * dt;
    const bool aligned =
        snapshot.end_effector_position &&
        (snapshot.end_effector_position->head<2>() - snapshot.object.position.head<2>()).norm() <=
            config_.pick.position_tolerance;
    vertical_offset_ = aligned ? std::max(config_.pick.grasp_height, vertical_offset_ - step)
                               : std::min(config_.pick.pregrasp_height, vertical_offset_ + step);
    return smooth(object_reference(snapshot, vertical_offset_, 2.0), changed, dt);
  }
  if (phase == PickPlacePhase::kCloseGripper || phase == PickPlacePhase::kVerifyGrasp)
    return smooth(object_reference(snapshot, vertical_offset_, 2.0), changed, dt);
  if (phase == PickPlacePhase::kLift)
    return smooth(object_reference(snapshot, config_.place.approach_height, 4.0), changed, dt);

  std::optional<Eigen::Vector3d> object_target;
  if (phase == PickPlacePhase::kTransfer)
    object_target = config_.place.position + Eigen::Vector3d(0, 0, config_.place.approach_height);
  else if (phase == PickPlacePhase::kLower)
    object_target = config_.place.position - Eigen::Vector3d(0, 0, 0.001);
  Eigen::Vector3d target;
  if (phase == PickPlacePhase::kRelease && release_position_)
    target = *release_position_;
  else if (object_target && snapshot.end_effector_position)
    target = *snapshot.end_effector_position + (*object_target - snapshot.object.position);
  else {
    target = config_.place.position + Eigen::Vector3d(0, 0, config_.place.approach_height);
    if (phase == PickPlacePhase::kRetreat && retreat_xy_) target.head<2>() = *retreat_xy_;
  }
  motion::DynamicReference raw;
  raw.position = target;
  raw.velocity.setZero();
  raw.acceleration.setZero();
  raw.position_weight = (phase == PickPlacePhase::kLower || phase == PickPlacePhase::kRelease ||
                         phase == PickPlacePhase::kRetreat)
                            ? 3.0
                            : 1.0;
  raw.orientation_weight = (phase == PickPlacePhase::kTransfer || phase == PickPlacePhase::kLower ||
                            phase == PickPlacePhase::kRelease || phase == PickPlacePhase::kRetreat)
                               ? 4.0
                               : 0.2;
  return smooth(raw, changed, dt);
}

}  // namespace core
