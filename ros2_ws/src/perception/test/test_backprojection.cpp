#include <gtest/gtest.h>

#include <cmath>

#include "perception/backprojection.hpp"
using namespace perception;
TEST(Backprojection, PinholeAndTransformRoundTrip) {
  PinholeIntrinsics k{400, 500, 320, 240};
  EXPECT_TRUE(backproject(360, 190, 2, k).isApprox(Eigen::Vector3d(.2, -.2, 2), 1e-12));
  Eigen::Vector3d t(.45, -.15, .35), p(.47, -.25, .24);
  Eigen::Quaterniond q(Eigen::AngleAxisd(M_PI / 2, Eigen::Vector3d::UnitZ()));
  EXPECT_TRUE(transform_point(inverse_transform_point(p, t, q), t, q).isApprox(p, 1e-12));
  EXPECT_THROW(backproject(1, 1, 0, k), PerceptionError);
}
