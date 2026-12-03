#include <gtest/gtest.h>

#include <chrono>
#include <limits>
#include <opencv2/imgproc.hpp>

#include "perception/detector.hpp"
using namespace perception;
TEST(Detector, SelectsLargestBlobAndMedianDepth) {
  cv::Mat rgb = cv::Mat::zeros(80, 100, CV_8UC3);
  cv::rectangle(rgb, {10, 10, 5, 5}, {255, 0, 0}, -1);
  cv::rectangle(rgb, {40, 30, 20, 20}, {255, 0, 0}, -1);
  cv::Mat depth(80, 100, CV_32FC1, std::numeric_limits<float>::quiet_NaN());
  depth(cv::Rect(40, 30, 20, 20)).setTo(1.2f);
  depth.at<float>(32, 42) = 2.8f;
  auto d = detect_largest_component(rgb, depth, color_classes()[0], 20);
  ASSERT_TRUE(d);
  EXPECT_DOUBLE_EQ(d->u, 49.5);
  EXPECT_DOUBLE_EQ(d->v, 39.5);
  EXPECT_NEAR(d->depth, 1.2, 1e-6);
}
TEST(Detector, ObstacleClassExcludesPandaAccentAndUsesCentroidDepth) {
  cv::Mat rgb = cv::Mat::zeros(60, 80, CV_8UC3), depth(60, 80, CV_32FC1, 1.1f);
  cv::rectangle(rgb, {5, 5, 30, 30}, {10, 138, 199}, -1);
  EXPECT_FALSE(detect_largest_component(rgb, depth, color_classes()[1], 20));
  cv::rectangle(rgb, {45, 15, 30, 30}, {51, 89, 242}, -1);
  depth(cv::Rect(57, 27, 6, 6)).setTo(1.0f);
  auto d = detect_largest_component(rgb, depth, color_classes()[1], 20);
  ASSERT_TRUE(d);
  EXPECT_NEAR(d->depth, 1.0, 1e-6);
}
TEST(Detector, AttachmentHelpersPreserveTwoHundredHertzContract) {
  EXPECT_TRUE(attachment_measurement_ready(1.0, .95, 1.03, .15));
  EXPECT_FALSE(attachment_measurement_ready(1.0, .8, 1.03, .15));
  EXPECT_TRUE(attachment_update_due(std::nullopt, 1));
  EXPECT_FALSE(attachment_update_due(1, 1.002));
  EXPECT_TRUE(attachment_update_due(1, 1.005));
  Eigen::Matrix4d current = Eigen::Matrix4d::Identity(), future = current;
  current.block<3, 1>(0, 3) << .4, -.1, .2;
  future = current;
  future(0, 3) += .0001;
  auto s = attached_state_from_joint_motion("target_object", 2, current, future,
                                            Eigen::Vector3d(.1, 0, 0), .001,
                                            Eigen::Vector3d(.08, 0, 0), 1.8, .5);
  EXPECT_TRUE(s.position.isApprox(Eigen::Vector3d(.5, -.1, .2), 1e-12));
  EXPECT_TRUE(s.velocity.isApprox(Eigen::Vector3d(.1, 0, 0), 1e-12));
}

TEST(Detector, FullResolutionTwoClassDetectionMeetsFrameBudget) {
  cv::Mat rgb = cv::Mat::zeros(240, 320, CV_8UC3), depth(240, 320, CV_32FC1, 1.0f);
  cv::rectangle(rgb, {80, 80, 35, 35}, {255, 0, 0}, -1);
  cv::circle(rgb, {220, 120}, 24, {51, 89, 242}, -1);
  for (const auto &color : color_classes())
    ASSERT_TRUE(detect_largest_component(rgb, depth, color, 20));
  constexpr int samples = 20;
  const auto start = std::chrono::steady_clock::now();
  for (int sample = 0; sample < samples; ++sample)
    for (const auto &color : color_classes())
      ASSERT_TRUE(detect_largest_component(rgb, depth, color, 20));
  const double average_milliseconds =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count() /
      samples;
  RecordProperty("average_milliseconds", average_milliseconds);
  EXPECT_LT(average_milliseconds, 10.0);
}
