#pragma once
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <array>
#include <opencv2/core.hpp>
#include <optional>
#include <string>
#include <vector>

#include "perception/tracker.hpp"
namespace perception {
struct HsvRange {
  cv::Scalar lower, upper;
};
struct ColorClass {
  std::string object_id;
  std::vector<HsvRange> ranges;
  double center_depth_offset_m{};
  bool use_centroid_depth{};
};
struct Detection {
  double u{}, v{}, depth{};
};
[[nodiscard]] const std::array<ColorClass, 2> &color_classes();
[[nodiscard]] std::optional<Detection> detect_largest_component(const cv::Mat &rgb,
                                                                const cv::Mat &depth,
                                                                const ColorClass &,
                                                                int minimum_pixels = 20);
[[nodiscard]] bool attachment_measurement_ready(std::optional<double>, std::optional<double>,
                                                double joint_stamp, double maximum_age);
[[nodiscard]] bool attachment_update_due(std::optional<double>, double stamp);
[[nodiscard]] TrackedState attached_state_from_joint_motion(
    const std::string &, double, const Eigen::Matrix4d &, const Eigen::Matrix4d &,
    const Eigen::Vector3d &, double, const Eigen::Vector3d &, std::optional<double>, double);
}  // namespace perception
