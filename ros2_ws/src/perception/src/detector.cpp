#include "perception/detector.hpp"

#include <algorithm>
#include <cmath>
#include <opencv2/imgproc.hpp>
namespace perception {
const std::array<ColorClass, 2> &color_classes() {
  static const std::array<ColorClass, 2> classes{
      {{"target_object",
        {{{0, 110, 80}, {12, 255, 255}}, {{168, 110, 80}, {179, 255, 255}}},
        .012,
        false},
       {"dynamic_obstacle", {{{110, 170, 100}, {128, 255, 255}}}, .07, true}}};
  return classes;
}
std::optional<Detection> detect_largest_component(const cv::Mat &rgb, const cv::Mat &depth,
                                                  const ColorClass &c, int minimum) {
  if (rgb.type() != CV_8UC3 || depth.type() != CV_32FC1 || rgb.rows != depth.rows ||
      rgb.cols != depth.cols)
    throw PerceptionError("RGB and depth images must be registered");
  cv::Mat hsv, mask = cv::Mat::zeros(depth.size(), CV_8U);
  cv::cvtColor(rgb, hsv, cv::COLOR_RGB2HSV);
  for (const auto &range : c.ranges) {
    cv::Mat part;
    cv::inRange(hsv, range.lower, range.upper, part);
    cv::bitwise_or(mask, part, mask);
  }
  const cv::Mat kernel = cv::Mat::ones(3, 3, CV_8U);
  cv::morphologyEx(mask, mask, cv::MORPH_OPEN, kernel);
  cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, kernel);
  cv::Mat labels, stats, centroids;
  int count = cv::connectedComponentsWithStats(mask, labels, stats, centroids);
  if (count <= 1) return {};
  int component = 1;
  for (int i = 2; i < count; ++i)
    if (stats.at<int>(i, cv::CC_STAT_AREA) > stats.at<int>(component, cv::CC_STAT_AREA))
      component = i;
  if (stats.at<int>(component, cv::CC_STAT_AREA) < minimum) return {};
  const double u = centroids.at<double>(component, 0), v = centroids.at<double>(component, 1);
  std::vector<float> all, center;
  const int cu = std::lround(u), cvv = std::lround(v);
  for (int y = 0; y < depth.rows; ++y)
    for (int x = 0; x < depth.cols; ++x)
      if (labels.at<int>(y, x) == component) {
        float d = depth.at<float>(y, x);
        if (std::isfinite(d) && d > 0) {
          all.push_back(d);
          if (std::abs(x - cu) <= 3 && std::abs(y - cvv) <= 3) center.push_back(d);
        }
      }
  auto &values = (c.use_centroid_depth && !center.empty()) ? center : all;
  if (values.empty()) return {};
  const auto middle = values.begin() + values.size() / 2;
  std::nth_element(values.begin(), middle, values.end());
  double median = *middle;
  if (values.size() % 2 == 0) {
    const auto lower = std::max_element(values.begin(), middle);
    median = (median + *lower) / 2;
  }
  return Detection{u, v, median};
}
bool attachment_measurement_ready(std::optional<double> contact, std::optional<double> measurement,
                                  double joint, double age) {
  return contact && measurement && joint >= *contact + .02 && *measurement >= *contact - age &&
         joint >= *measurement;
}
bool attachment_update_due(std::optional<double> previous, double stamp) {
  return !previous || stamp - *previous + 1e-12 >= .005;
}
TrackedState attached_state_from_joint_motion(
    const std::string &id, double stamp, const Eigen::Matrix4d &current,
    const Eigen::Matrix4d &future, const Eigen::Vector3d &local, double horizon,
    const Eigen::Vector3d &previous, std::optional<double> previous_stamp, double maximum) {
  if (id.empty() || !std::isfinite(stamp) || !std::isfinite(horizon) || horizon <= 0 ||
      !current.array().isFinite().all() || !future.array().isFinite().all() ||
      !local.array().isFinite().all() || !previous.array().isFinite().all())
    throw PerceptionError("invalid attached state input");
  Eigen::Vector4d h;
  h << local, 1;
  Eigen::Vector3d position = (current * h).head<3>(), future_position = (future * h).head<3>();
  const Eigen::Vector3d velocity = bound_speed((future_position - position) / horizon, maximum);
  Eigen::Vector3d acceleration = Eigen::Vector3d::Zero();
  if (previous_stamp && stamp > *previous_stamp)
    acceleration = (velocity - previous) / (stamp - *previous_stamp);
  return {id, stamp, position, velocity, acceleration, Eigen::Matrix3d::Identity() * 4e-6, true};
}
}  // namespace perception
