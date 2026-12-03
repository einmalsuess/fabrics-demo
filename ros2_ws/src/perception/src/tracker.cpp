#include "perception/tracker.hpp"

#include <Eigen/QR>
#include <algorithm>
#include <cmath>
namespace perception {
Eigen::Vector3d bound_speed(const Eigen::Vector3d &v, double maximum) {
  if (!v.array().isFinite().all() || std::isnan(maximum) || maximum <= 0)
    throw PerceptionError("invalid velocity bound");
  const double speed = v.norm();
  return speed > maximum ? v * (maximum / speed) : v;
}
MultiTargetTracker::MultiTargetTracker(double process, double stale, int misses, double maximum)
    : process_sigma_(process), stale_seconds_(stale), maximum_speed_(maximum), max_missed_(misses) {
  if (!std::isfinite(process) || !std::isfinite(stale) || process <= 0 || stale <= 0 ||
      misses <= 0 || std::isnan(maximum) || maximum <= 0)
    throw PerceptionError("tracker limits must be positive");
}
void MultiTargetTracker::seed(const TrackedState &s) {
  if (s.object_id.empty() || !std::isfinite(s.source_stamp) ||
      !s.position.array().isFinite().all() || !s.acceleration.array().isFinite().all() ||
      !s.covariance.array().isFinite().all())
    throw PerceptionError("seeded track must be finite");
  tracks_.insert_or_assign(
      s.object_id, Track{s.source_stamp, s.position, bound_speed(s.velocity, maximum_speed_),
                         s.acceleration, s.covariance, 0});
}
TrackedState MultiTargetTracker::update(const TrackedMeasurement &m) {
  if (m.object_id.empty() || !std::isfinite(m.stamp) || !m.position.array().isFinite().all() ||
      !m.covariance.array().isFinite().all())
    throw PerceptionError("measurement must be finite");
  auto it = tracks_.find(m.object_id);
  Track track{m.stamp,      m.position, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(),
              m.covariance, 0};
  if (it != tracks_.end()) {
    const Track &p = it->second;
    const double dt = m.stamp - p.stamp;
    if (dt <= 0) throw PerceptionError("out of order measurement for " + m.object_id);
    const Eigen::Vector3d predicted = p.position + p.velocity * dt;
    const Eigen::Matrix3d innovation = p.covariance + m.covariance;
    const Eigen::Matrix3d gain =
        p.covariance * innovation.completeOrthogonalDecomposition().pseudoInverse();
    const Eigen::Vector3d velocity =
        bound_speed(.35 * p.velocity + .65 * (m.position - p.position) / dt, maximum_speed_);
    track = {m.stamp,
             predicted + gain * (m.position - predicted),
             velocity,
             (velocity - p.velocity) / dt,
             (Eigen::Matrix3d::Identity() - gain) * p.covariance +
                 Eigen::Matrix3d::Identity() * std::pow(process_sigma_ * dt, 2),
             0};
  }
  tracks_.insert_or_assign(m.object_id, track);
  return predict(m.object_id, m.stamp);
}
void MultiTargetTracker::missed(const std::string &id) {
  auto it = tracks_.find(id);
  if (it != tracks_.end()) ++it->second.misses;
}
TrackedState MultiTargetTracker::predict(const std::string &id, double now) const {
  auto it = tracks_.find(id);
  if (it == tracks_.end() || !std::isfinite(now))
    throw PerceptionError("unknown track or invalid prediction time");
  const Track &t = it->second;
  const double age = std::max(0.0, now - t.stamp);
  return {id,
          t.stamp,
          t.position + t.velocity * age,
          t.velocity,
          t.acceleration,
          t.covariance + Eigen::Matrix3d::Identity() * std::pow(process_sigma_ * age, 2),
          age <= stale_seconds_ && t.misses < max_missed_};
}
std::vector<std::string> MultiTargetTracker::object_ids() const {
  std::vector<std::string> result;
  for (const auto &item : tracks_) result.push_back(item.first);
  return result;
}
}  // namespace perception
