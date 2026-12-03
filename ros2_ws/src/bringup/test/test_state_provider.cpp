#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include "bringup/state_provider.hpp"

using namespace bringup;

namespace {
void stamp(std_msgs::msg::Header &header, double seconds) {
  header.stamp.sec = static_cast<std::int32_t>(seconds);
  header.stamp.nanosec = static_cast<std::uint32_t>((seconds - header.stamp.sec) * 1e9);
}

sensor_msgs::msg::JointState joints(double time) {
  sensor_msgs::msg::JointState result;
  stamp(result.header, time);
  result.name = {"panda_joint4", "panda_finger_joint1", "panda_joint1",
                 "panda_joint7", "panda_joint2",        "panda_finger_joint2",
                 "panda_joint6", "panda_joint3",        "panda_joint5"};
  result.position = {-2.3, .03, .1, .7, -.7, .03, 1.5, .2, .4};
  result.velocity.resize(result.name.size());
  for (std::size_t i = 0; i < result.velocity.size(); ++i) result.velocity[i] = i * .01;
  return result;
}

interfaces::msg::TrackedRigidBody body(const std::string &id, double published,
                                                          double source, double x) {
  interfaces::msg::TrackedRigidBody result;
  stamp(result.header, published);
  result.source_stamp.sec = static_cast<std::int32_t>(source);
  result.source_stamp.nanosec =
      static_cast<std::uint32_t>((source - result.source_stamp.sec) * 1e9);
  result.object_id = id;
  result.pose.position.x = x;
  result.pose.position.z = .2;
  result.pose.orientation.w = 1.;
  result.position_covariance = {1e-5, 0., 0., 0., 1e-5, 0., 0., 0., 1e-5};
  result.valid = true;
  return result;
}

void provide_required(StateProvider &provider, double time = 1.) {
  provider.accept(joints(time));
  interfaces::msg::TrackedRigidBodyArray bodies;
  stamp(bodies.header, time);
  bodies.bodies = {body("target_object", time, time, .5), body("obstacle_blue", time, time, .55)};
  provider.accept(bodies);
  interfaces::msg::GraspContact contact;
  stamp(contact.header, time);
  contact.valid = true;
  provider.accept(contact);
  geometry_msgs::msg::WrenchStamped wrench;
  stamp(wrench.header, time);
  wrench.wrench.force.x = 3.;
  wrench.wrench.force.y = 4.;
  provider.accept(wrench);
}
}  // namespace

TEST(StateProvider, MapsArbitraryJointOrderAndBuildsMeasuredSnapshot) {
  const auto config = core::load_config(PHASE3_CONFIG_PATH);
  StateProvider provider(config);
  provide_required(provider);
  const auto snapshot = provider.read(1.02);
  EXPECT_NEAR(snapshot.robot.q(0), .1, 1e-12);
  EXPECT_NEAR(snapshot.robot.q(3), -2.3, 1e-12);
  EXPECT_NEAR(snapshot.gripper_width, .06, 1e-12);
  EXPECT_EQ(snapshot.obstacles.size(), 1U);
  EXPECT_TRUE(snapshot.object.valid);
  EXPECT_NEAR(provider.wrench_norm(), 5., 1e-12);
  EXPECT_TRUE(std::isfinite(snapshot.contacts.minimum_clearance));
}

TEST(StateProvider, RejectsMissingDuplicateAndStaleJointState) {
  const auto config = core::load_config(PHASE3_CONFIG_PATH);
  StateProvider provider(config);
  provide_required(provider);
  auto missing = joints(2.);
  missing.name.erase(missing.name.begin());
  missing.position.erase(missing.position.begin());
  missing.velocity.erase(missing.velocity.begin());
  provider.accept(missing);
  EXPECT_THROW(provider.read(2.01), StateUnavailable);
  auto duplicate = joints(3.);
  duplicate.name.back() = "panda_joint1";
  provider.accept(duplicate);
  EXPECT_THROW(provider.read(3.01), StateUnavailable);
  provider.accept(joints(4.));
  EXPECT_THROW(provider.read(4.051), StateUnavailable);
}

TEST(StateProvider, UsesSourceStampForBodyStalenessAndRejectsBadCovariance) {
  const auto config = core::load_config(PHASE3_CONFIG_PATH);
  StateProvider provider(config);
  provider.accept(joints(5.14));
  interfaces::msg::TrackedRigidBodyArray bodies;
  stamp(bodies.header, 5.14);
  bodies.bodies = {body("target_object", 5.14, 4.98, .5)};
  provider.accept(bodies);
  interfaces::msg::GraspContact contact;
  stamp(contact.header, 5.14);
  contact.valid = true;
  provider.accept(contact);
  geometry_msgs::msg::WrenchStamped wrench;
  stamp(wrench.header, 5.14);
  provider.accept(wrench);
  EXPECT_FALSE(provider.read(5.14).object.valid);
  auto malformed = body("target_object", 6., 6., .5);
  malformed.position_covariance[0] = -1.;
  bodies.bodies = {malformed};
  provider.accept(bodies);
  provider.accept(joints(6.));
  stamp(contact.header, 6.);
  provider.accept(contact);
  stamp(wrench.header, 6.);
  provider.accept(wrench);
  EXPECT_THROW(provider.read(6.01), StateUnavailable);
}

TEST(StateProvider, RequiresFreshCoherentContactAndWrench) {
  const auto config = core::load_config(PHASE3_CONFIG_PATH);
  StateProvider provider(config);
  provide_required(provider, 8.);
  EXPECT_THROW(provider.read(8.051), StateUnavailable);
  EXPECT_THROW(provider.read(7.99), StateUnavailable);
}

TEST(StateProvider, LatchesCollisionUntilExplicitFaultReset) {
  const auto config = core::load_config(PHASE3_CONFIG_PATH);
  StateProvider provider(config);
  provide_required(provider, 9.);
  std_msgs::msg::Bool collision;
  collision.data = true;
  provider.accept_collision(collision);
  collision.data = false;
  provider.accept_collision(collision);
  EXPECT_TRUE(provider.collision_latched());
  EXPECT_TRUE(provider.read(9.01).contacts.forbidden_contact);
  EXPECT_TRUE(provider.clear_latched_faults());
  EXPECT_FALSE(provider.collision_latched());
  EXPECT_FALSE(provider.read(9.01).contacts.forbidden_contact);
}

TEST(StateProvider, LatchesNonFiniteWrenchAsInvalidSensorFault) {
  const auto config = core::load_config(PHASE3_CONFIG_PATH);
  StateProvider provider(config);
  provide_required(provider, 10.);
  geometry_msgs::msg::WrenchStamped invalid;
  stamp(invalid.header, 10.01);
  invalid.wrench.force.x = std::numeric_limits<double>::quiet_NaN();
  provider.accept(invalid);
  EXPECT_TRUE(provider.invalid_sensor_latched());
  EXPECT_THROW(provider.read(10.02), InvalidStateData);
  geometry_msgs::msg::WrenchStamped recovered;
  stamp(recovered.header, 10.02);
  provider.accept(recovered);
  EXPECT_TRUE(provider.clear_latched_faults());
  EXPECT_FALSE(provider.invalid_sensor_latched());
}
