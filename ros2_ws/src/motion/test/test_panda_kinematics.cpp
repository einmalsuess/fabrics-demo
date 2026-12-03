#include <gtest/gtest.h>

#include <array>
#include <boost/property_tree/json_parser.hpp>
#include <boost/property_tree/ptree.hpp>
#include <cmath>
#include <string>

#include "motion/panda_kinematics.hpp"

namespace motion {
namespace {

using boost::property_tree::ptree;

template <int Rows, int Cols>
Eigen::Matrix<double, Rows, Cols> read_matrix(const ptree &tree) {
  Eigen::Matrix<double, Rows, Cols> result;
  int row = 0;
  for (const auto &row_node : tree) {
    int column = 0;
    for (const auto &value : row_node.second) {
      result(row, column) = value.second.get_value<double>();
      ++column;
    }
    ++row;
  }
  return result;
}

JointVector read_joint_vector(const ptree &tree) {
  JointVector result;
  int index = 0;
  for (const auto &value : tree) {
    result(index++) = value.second.get_value<double>();
  }
  return result;
}

TEST(PandaKinematics, MatchesEveryFrozenTransformAndJacobian) {
  ptree oracle;
  boost::property_tree::read_json(MOTION_REFERENCE_PATH, oracle);
  const PandaKinematics kinematics;

  for (const auto &case_node : oracle.get_child("kinematics_cases")) {
    const auto &record = case_node.second;
    const JointVector q = read_joint_vector(record.get_child("q"));
    for (const auto &frame_node : record.get_child("frames")) {
      const std::string &frame = frame_node.first;
      const auto expected_transform = read_matrix<4, 4>(frame_node.second.get_child("transform"));
      const auto expected_jacobian =
          read_matrix<3, 7>(frame_node.second.get_child("translation_jacobian"));

      EXPECT_TRUE(kinematics.transform(q, frame).isApprox(expected_transform, 2e-11))
          << record.get<std::string>("name") << ": " << frame;
      EXPECT_TRUE(kinematics.translation_jacobian(q, frame).isApprox(expected_jacobian, 2e-10))
          << record.get<std::string>("name") << ": " << frame;
    }
  }
}

TEST(PandaKinematics, AnalyticJacobianMatchesCentralDifference) {
  const PandaKinematics kinematics;
  JointVector q;
  q << 0.18, -0.62, 0.31, -2.24, -0.27, 2.08, 0.73;
  constexpr double epsilon = 1e-6;

  for (const std::string_view frame : PandaKinematics::supported_frames()) {
    Eigen::Matrix<double, 3, 7> finite_difference;
    for (int joint = 0; joint < 7; ++joint) {
      JointVector plus = q;
      JointVector minus = q;
      plus(joint) += epsilon;
      minus(joint) -= epsilon;
      finite_difference.col(joint) = (kinematics.transform(plus, frame).block<3, 1>(0, 3) -
                                      kinematics.transform(minus, frame).block<3, 1>(0, 3)) /
                                     (2.0 * epsilon);
    }
    EXPECT_TRUE(kinematics.translation_jacobian(q, frame).isApprox(finite_difference, 2e-8))
        << frame;
  }
}

TEST(PandaKinematics, RejectsUnknownFrameAndInvalidSymbolicShape) {
  const PandaKinematics kinematics;
  EXPECT_THROW(kinematics.transform(JointVector::Zero(), "not_a_panda_frame"),
               FabricConfigurationError);
  EXPECT_THROW(kinematics.transform(casadi::SX::sym("bad_q", 6), "panda_link9"),
               FabricConfigurationError);
}

}  // namespace
}  // namespace motion
