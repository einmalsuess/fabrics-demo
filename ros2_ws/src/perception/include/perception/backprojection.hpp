#pragma once
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <stdexcept>
namespace perception {
class PerceptionError : public std::runtime_error {
  using std::runtime_error::runtime_error;
};
struct PinholeIntrinsics {
  double fx{}, fy{}, cx{}, cy{};
  void validate() const;
};
[[nodiscard]] Eigen::Vector3d backproject(double u, double v, double depth,
                                          const PinholeIntrinsics &);
[[nodiscard]] Eigen::Vector3d transform_point(const Eigen::Vector3d &, const Eigen::Vector3d &,
                                              const Eigen::Quaterniond &);
[[nodiscard]] Eigen::Vector3d inverse_transform_point(const Eigen::Vector3d &,
                                                      const Eigen::Vector3d &,
                                                      const Eigen::Quaterniond &);
}  // namespace perception
