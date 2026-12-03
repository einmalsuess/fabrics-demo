#include "perception/backprojection.hpp"

#include <cmath>
namespace perception {
void PinholeIntrinsics::validate() const {
  if (!std::isfinite(fx) || !std::isfinite(fy) || !std::isfinite(cx) || !std::isfinite(cy) ||
      fx <= 0 || fy <= 0)
    throw PerceptionError("invalid pinhole intrinsics");
}
Eigen::Vector3d backproject(double u, double v, double d, const PinholeIntrinsics &k) {
  k.validate();
  if (!std::isfinite(u) || !std::isfinite(v) || !std::isfinite(d) || d <= 0)
    throw PerceptionError("depth must be finite and positive");
  return {(u - k.cx) * d / k.fx, (v - k.cy) * d / k.fy, d};
}
Eigen::Vector3d transform_point(const Eigen::Vector3d &p, const Eigen::Vector3d &t,
                                const Eigen::Quaterniond &q) {
  if (!p.array().isFinite().all() || !t.array().isFinite().all() ||
      !q.coeffs().array().isFinite().all() || q.norm() <= 1e-12)
    throw PerceptionError("invalid transform");
  return q.normalized() * p + t;
}
Eigen::Vector3d inverse_transform_point(const Eigen::Vector3d &p, const Eigen::Vector3d &t,
                                        const Eigen::Quaterniond &q) {
  if (!p.array().isFinite().all() || !t.array().isFinite().all() ||
      !q.coeffs().array().isFinite().all() || q.norm() <= 1e-12)
    throw PerceptionError("invalid transform");
  return q.normalized().conjugate() * (p - t);
}
}  // namespace perception
