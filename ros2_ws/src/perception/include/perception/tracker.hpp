#pragma once
#include <Eigen/Core>
#include <limits>
#include <map>
#include <string>
#include <vector>

#include "perception/backprojection.hpp"
namespace perception {
struct TrackedMeasurement {
  std::string object_id;
  double stamp{};
  Eigen::Vector3d position;
  Eigen::Matrix3d covariance;
};
struct TrackedState {
  std::string object_id;
  double source_stamp{};
  Eigen::Vector3d position, velocity, acceleration;
  Eigen::Matrix3d covariance;
  bool valid{};
};
[[nodiscard]] Eigen::Vector3d bound_speed(const Eigen::Vector3d &, double maximum_speed);
class MultiTargetTracker {
 public:
  MultiTargetTracker(double process_sigma, double stale_seconds, int max_missed,
                     double maximum_speed = std::numeric_limits<double>::infinity());
  void seed(const TrackedState &);
  [[nodiscard]] TrackedState update(const TrackedMeasurement &);
  void missed(const std::string &);
  [[nodiscard]] TrackedState predict(const std::string &, double now) const;
  [[nodiscard]] std::vector<std::string> object_ids() const;
  [[nodiscard]] double stale_seconds() const noexcept { return stale_seconds_; }

 private:
  struct Track {
    double stamp;
    Eigen::Vector3d position, velocity, acceleration;
    Eigen::Matrix3d covariance;
    int misses{};
  };
  double process_sigma_, stale_seconds_, maximum_speed_;
  int max_missed_;
  std::map<std::string, Track> tracks_;
};
}  // namespace perception
