#include "motion/panda_kinematics.hpp"

#include <array>
#include <cmath>
#include <string>

#include "motion/errors.hpp"

namespace motion {
namespace {

constexpr double kHalfPi = 1.57079632679;
constexpr double kMinusQuarterPi = -0.785398163397;

struct JointOrigin {
  Eigen::Vector3d translation;
  double roll;
};

const std::array<JointOrigin, 7> kJointOrigins{{
    {{0.0, 0.0, 0.333}, 0.0},
    {{0.0, 0.0, 0.0}, -kHalfPi},
    {{0.0, -0.316, 0.0}, kHalfPi},
    {{0.0825, 0.0, 0.0}, kHalfPi},
    {{-0.0825, 0.384, 0.0}, -kHalfPi},
    {{0.0, 0.0, 0.0}, kHalfPi},
    {{0.088, 0.0, 0.0}, kHalfPi},
}};

int joint_count_for(std::string_view frame) {
  if (frame == "panda_link3") return 3;
  if (frame == "panda_link4") return 4;
  if (frame == "panda_link5") return 5;
  if (frame == "panda_link6") return 6;
  if (frame == "panda_link7" || frame == "panda_link9" || frame == "panda_grasp") {
    return 7;
  }
  throw FabricConfigurationError("unsupported Panda frame: " + std::string(frame));
}

casadi::SX symbolic_fixed_transform(double x, double y, double z, double roll,
                                    const casadi::SX &yaw) {
  casadi::SX result = casadi::SX::eye(4);
  const double cr = std::cos(roll);
  const double sr = std::sin(roll);
  const casadi::SX cy = cos(yaw);
  const casadi::SX sy = sin(yaw);
  result(0, 0) = cy;
  result(0, 1) = -sy;
  result(1, 0) = cr * sy;
  result(1, 1) = cr * cy;
  result(1, 2) = -sr;
  result(2, 0) = sr * sy;
  result(2, 1) = sr * cy;
  result(2, 2) = cr;
  result(0, 3) = x;
  result(1, 3) = y;
  result(2, 3) = z;
  return result;
}

casadi::SX symbolic_fixed_transform(double x, double y, double z, double roll, double yaw = 0.0) {
  return symbolic_fixed_transform(x, y, z, roll, casadi::SX(yaw));
}

}  // namespace

PandaKinematics::PandaKinematics() {
  const casadi::SX q = casadi::SX::sym("q", 7);
  for (const std::string_view frame : supported_frames()) {
    const casadi::SX frame_transform = transform(q, frame);
    const casadi::SX position = frame_transform(casadi::Slice(0, 3), 3);
    const casadi::SX jacobian = casadi::SX::jacobian(position, q);
    const std::string name(frame);
    transform_functions_.emplace(
        name, casadi::Function("panda_transform_" + name, {q}, {frame_transform}));
    jacobian_functions_.emplace(
        name, casadi::Function("panda_translation_jacobian_" + name, {q}, {jacobian}));
  }
}

PandaKinematics::Transform PandaKinematics::transform(const JointVector &q,
                                                      std::string_view frame) const {
  if (!q.array().isFinite().all()) {
    throw FabricEvaluationError("Panda joint position contains a non-finite value");
  }
  joint_count_for(frame);
  const auto function = transform_functions_.find(std::string(frame));
  if (function == transform_functions_.end()) {
    throw FabricConfigurationError("unsupported Panda frame: " + std::string(frame));
  }
  const casadi::DM q_value(std::vector<double>(q.data(), q.data() + q.size()));
  const casadi::DM value = function->second(std::vector<casadi::DM>{q_value}).front();
  Transform result;
  for (int row = 0; row < 4; ++row) {
    for (int column = 0; column < 4; ++column) {
      result(row, column) = static_cast<double>(value(row, column));
    }
  }
  return result;
}

PandaKinematics::TranslationJacobian PandaKinematics::translation_jacobian(
    const JointVector &q, std::string_view frame) const {
  if (!q.array().isFinite().all()) {
    throw FabricEvaluationError("Panda joint position contains a non-finite value");
  }
  joint_count_for(frame);
  const auto function = jacobian_functions_.find(std::string(frame));
  if (function == jacobian_functions_.end()) {
    throw FabricConfigurationError("unsupported Panda frame: " + std::string(frame));
  }
  const casadi::DM q_value(std::vector<double>(q.data(), q.data() + q.size()));
  const casadi::DM value = function->second(std::vector<casadi::DM>{q_value}).front();
  TranslationJacobian result;
  for (int row = 0; row < 3; ++row) {
    for (int column = 0; column < 7; ++column) {
      result(row, column) = static_cast<double>(value(row, column));
    }
  }
  return result;
}

casadi::SX PandaKinematics::transform(const casadi::SX &q, std::string_view frame) const {
  if (q.size1() != 7 || q.size2() != 1) {
    throw FabricConfigurationError("symbolic Panda joint position must have shape 7x1");
  }
  const int joint_count = joint_count_for(frame);
  casadi::SX result = casadi::SX::eye(4);
  for (int joint = 0; joint < joint_count; ++joint) {
    const auto &origin = kJointOrigins.at(joint);
    result = casadi::SX::mtimes(
        result, symbolic_fixed_transform(origin.translation.x(), origin.translation.y(),
                                         origin.translation.z(), origin.roll, q(joint)));
  }
  if (frame == "panda_link9" || frame == "panda_grasp") {
    result = casadi::SX::mtimes(result, symbolic_fixed_transform(0.0, 0.0, 0.107, 0.0));
    result = casadi::SX::mtimes(result, symbolic_fixed_transform(0.0, 0.0, 0.020, 0.0));
  }
  if (frame == "panda_grasp") {
    result =
        casadi::SX::mtimes(result, symbolic_fixed_transform(0.0, 0.0, 0.085, 0.0, kMinusQuarterPi));
  }
  return result;
}

}  // namespace motion
