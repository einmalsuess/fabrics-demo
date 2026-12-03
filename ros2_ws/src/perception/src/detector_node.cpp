#include <cv_bridge/cv_bridge.hpp>
#include <rclcpp/rclcpp.hpp>
#if __has_include(<message_filters/subscriber.hpp>)
#include <message_filters/subscriber.hpp>
#include <message_filters/sync_policies/approximate_time.hpp>
#include <message_filters/synchronizer.hpp>
#else
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>
#endif
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>

#include <algorithm>
#include <interfaces/msg/grasp_contact.hpp>
#include <interfaces/msg/tracked_rigid_body.hpp>
#include <interfaces/msg/tracked_rigid_body_array.hpp>
#include <memory>
#include <optional>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <unordered_map>

#include "motion/panda_kinematics.hpp"
#include "perception/backprojection.hpp"
#include "perception/detector.hpp"
#include "perception/tracker.hpp"

namespace perception {
namespace {
double seconds(const builtin_interfaces::msg::Time &stamp) {
  return stamp.sec + stamp.nanosec * 1e-9;
}
builtin_interfaces::msg::Time stamp(double value) {
  builtin_interfaces::msg::Time result;
  value = std::max(0.0, value);
  result.sec = static_cast<int32_t>(value);
  result.nanosec = static_cast<uint32_t>(std::llround((value - result.sec) * 1e9));
  if (result.nanosec == 1000000000u) {
    ++result.sec;
    result.nanosec = 0;
  }
  return result;
}
Eigen::Matrix4d hand_transform(const motion::PandaKinematics &k,
                               const motion::JointVector &q) {
  Eigen::Matrix4d value = k.transform(q, "panda_grasp");
  Eigen::Matrix4d offset = Eigen::Matrix4d::Identity();
  offset(2, 3) = -.105;
  return value * offset;
}

// Lyrical takes rclcpp::QoS; older message_filters takes an rmw QoS profile.
template <typename Subscriber, typename Node>
auto subscribe_sensor(Subscriber &subscriber, Node *node, const std::string &topic,
                      const rclcpp::QoS &qos, int)
    -> decltype(subscriber.subscribe(node, topic, qos), void()) {
  subscriber.subscribe(node, topic, qos);
}
template <typename Subscriber, typename Node>
auto subscribe_sensor(Subscriber &subscriber, Node *node, const std::string &topic,
                      const rclcpp::QoS &qos, long)
    -> decltype(subscriber.subscribe(node, topic, qos.get_rmw_qos_profile()), void()) {
  subscriber.subscribe(node, topic, qos.get_rmw_qos_profile());
}
}  // namespace

class DetectorNode final : public rclcpp::Node {
  using Image = sensor_msgs::msg::Image;
  using Info = sensor_msgs::msg::CameraInfo;
  using Policy = message_filters::sync_policies::ApproximateTime<Image, Image, Info>;

 public:
  DetectorNode()
      : Node("rgbd_detector"),
        maximum_speed_(declare_parameter("maximum_tracked_speed_m_s", .5)),
        tracker_(declare_parameter("process_sigma", .2), declare_parameter("stale_seconds", .15),
                 declare_parameter("max_missed", 5), maximum_speed_),
        tf_buffer_(get_clock()),
        tf_listener_(tf_buffer_) {
    world_frame_ = declare_parameter("world_frame", std::string("world"));
    depth_sigma_ = declare_parameter("depth_sigma_m", .005);
    pixel_sigma_ = declare_parameter("pixel_sigma", .5);
    minimum_pixels_ = declare_parameter("minimum_pixels", 20);
    auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort();
    subscribe_sensor(rgb_, this, "/camera/color/image_raw", qos, 0);
    subscribe_sensor(depth_, this, "/camera/depth/image_rect_raw", qos, 0);
    subscribe_sensor(info_, this, "/camera/color/camera_info", qos, 0);
    synchronizer_ =
        std::make_shared<message_filters::Synchronizer<Policy>>(Policy(10), rgb_, depth_, info_);
    synchronizer_->setMaxIntervalDuration(rclcpp::Duration::from_seconds(.02));
    synchronizer_->registerCallback(&DetectorNode::images, this);
    secondary_enabled_ = declare_parameter("secondary_camera_enabled", false);
    if (secondary_enabled_) {
      subscribe_sensor(secondary_rgb_, this, "/camera_secondary/color/image_raw", qos, 0);
      subscribe_sensor(secondary_depth_, this, "/camera_secondary/depth/image_rect_raw", qos, 0);
      subscribe_sensor(secondary_info_, this, "/camera_secondary/color/camera_info", qos, 0);
      secondary_synchronizer_ = std::make_shared<message_filters::Synchronizer<Policy>>(
          Policy(10), secondary_rgb_, secondary_depth_, secondary_info_);
      secondary_synchronizer_->setMaxIntervalDuration(rclcpp::Duration::from_seconds(.02));
      secondary_synchronizer_->registerCallback(&DetectorNode::images, this);
    }
    contact_subscription_ = create_subscription<interfaces::msg::GraspContact>(
        "/grasp_contact", 5, std::bind(&DetectorNode::contact, this, std::placeholders::_1));
    joint_subscription_ = create_subscription<sensor_msgs::msg::JointState>(
        "/joint_states", 5, std::bind(&DetectorNode::joint, this, std::placeholders::_1));
    publisher_ = create_publisher<interfaces::msg::TrackedRigidBodyArray>(
        "/tracked_bodies", rclcpp::QoS(rclcpp::KeepLast(5)).reliable());
    timer_ =
        create_wall_timer(std::chrono::milliseconds(5), std::bind(&DetectorNode::publish, this));
  }

 private:
  void images(const Image::ConstSharedPtr &rgb, const Image::ConstSharedPtr &depth,
              const Info::ConstSharedPtr &info) {
    geometry_msgs::msg::TransformStamped transform;
    try {
      transform = tf_buffer_.lookupTransform(world_frame_, rgb->header.frame_id, rgb->header.stamp,
                                             rclcpp::Duration::from_seconds(.01));
    } catch (const std::exception &error) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "dropping RGB-D sample without TF: %s",
                           error.what());
      return;
    }
    cv::Mat rgb_image, depth_image;
    try {
      rgb_image = cv_bridge::toCvShare(rgb, "rgb8")->image;
      depth_image = cv_bridge::toCvShare(depth, "32FC1")->image;
    } catch (const cv_bridge::Exception &error) {
      RCLCPP_WARN(get_logger(), "invalid RGB-D encoding: %s", error.what());
      return;
    }
    const PinholeIntrinsics intrinsics{info->k[0], info->k[4], info->k[2], info->k[5]};
    const Eigen::Vector3d translation(transform.transform.translation.x,
                                      transform.transform.translation.y,
                                      transform.transform.translation.z);
    const Eigen::Quaterniond rotation(
        transform.transform.rotation.w, transform.transform.rotation.x,
        transform.transform.rotation.y, transform.transform.rotation.z);
    const double source = seconds(rgb->header.stamp);
    for (const auto &color : color_classes()) {
      if (attached_ && color.object_id == "target_object") continue;
      auto detection = detect_largest_component(rgb_image, depth_image, color, minimum_pixels_);
      if (!detection) {
        // A missed detection in one view does not invalidate an observation from the other.
        if (!secondary_enabled_) tracker_.missed(color.object_id);
        continue;
      }
      if (secondary_enabled_) {
        const auto prior = last_accepted_source_.find(color.object_id);
        if (prior != last_accepted_source_.end() && source <= prior->second) continue;
      }
      try {
        Eigen::Vector3d point =
            transform_point(backproject(detection->u, detection->v,
                                        detection->depth + color.center_depth_offset_m, intrinsics),
                            translation, rotation);
        Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
        covariance(0, 0) = std::pow(detection->depth * pixel_sigma_ / intrinsics.fx, 2);
        covariance(1, 1) = std::pow(detection->depth * pixel_sigma_ / intrinsics.fy, 2);
        covariance(2, 2) = depth_sigma_ * depth_sigma_;
        static_cast<void>(tracker_.update({color.object_id, source, point, covariance}));
        if (secondary_enabled_) last_accepted_source_[color.object_id] = source;
        if (color.object_id == "target_object") {
          last_measurement_stamp_ = source;
          last_measurement_position_ = point;
        }
      } catch (const PerceptionError &error) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "dropping measurement: %s",
                             error.what());
      }
    }
  }
  void contact(const interfaces::msg::GraspContact::SharedPtr message) {
    const bool bilateral = message->valid && message->left_contact && message->right_contact;
    if (bilateral && !bilateral_contact_)
      contact_start_stamp_ = seconds(message->header.stamp);
    else if (!bilateral && !attached_)
      contact_start_stamp_.reset();
    bilateral_contact_ = bilateral;
  }
  void joint(const sensor_msgs::msg::JointState::SharedPtr message) {
    auto finger_it = std::find(message->name.begin(), message->name.end(), "panda_finger_joint1");
    if (finger_it == message->name.end()) return;
    const size_t finger = std::distance(message->name.begin(), finger_it);
    if (finger >= message->position.size()) return;
    const double time = seconds(message->header.stamp);
    if (!attached_ && !(bilateral_contact_ && message->position[finger] <= .025 &&
                        attachment_measurement_ready(contact_start_stamp_, last_measurement_stamp_,
                                                     time, tracker_.stale_seconds())))
      return;
    const bool releasing = attached_ && message->position[finger] >= .03;
    if (attached_ && !releasing && !attachment_update_due(attached_stamp_, time)) return;
    motion::JointVector q, qdot = motion::JointVector::Zero();
    for (int j = 0; j < 7; ++j) {
      auto it = std::find(message->name.begin(), message->name.end(),
                          "panda_joint" + std::to_string(j + 1));
      if (it == message->name.end()) return;
      size_t i = std::distance(message->name.begin(), it);
      if (i >= message->position.size()) return;
      q(j) = message->position[i];
      if (i < message->velocity.size()) qdot(j) = message->velocity[i];
    }
    constexpr double horizon = .001;
    const auto current = hand_transform(kinematics_, q),
               future = hand_transform(kinematics_, q + horizon * qdot);
    if (!attached_) {
      if (!last_measurement_position_) return;
      hand_to_object_ = current.block<3, 3>(0, 0).transpose() *
                        (*last_measurement_position_ - current.block<3, 1>(0, 3));
      auto tracked = tracker_.predict("target_object", time);
      attached_velocity_ = tracked.velocity;
      attached_stamp_ = time;
      attached_ = true;
    }
    auto state = attached_state_from_joint_motion("target_object", time, current, future,
                                                  *hand_to_object_, horizon, attached_velocity_,
                                                  attached_stamp_, maximum_speed_);
    attached_state_ = state;
    attached_velocity_ = state.velocity;
    attached_stamp_ = time;
    if (releasing) {
      tracker_.seed(state);
      if (secondary_enabled_) last_accepted_source_[state.object_id] = state.source_stamp;
      attached_ = false;
      hand_to_object_.reset();
      attached_state_.reset();
      attached_stamp_.reset();
      attached_velocity_.setZero();
    }
  }
  void publish() {
    const double now = get_clock()->now().seconds();
    interfaces::msg::TrackedRigidBodyArray array;
    array.header.frame_id = world_frame_;
    array.header.stamp = stamp(now);
    for (const auto &id : tracker_.object_ids()) {
      TrackedState state =
          (id == "target_object" && attached_state_) ? *attached_state_ : tracker_.predict(id, now);
      if (id == "target_object" && attached_state_)
        state.valid = now - state.source_stamp <= tracker_.stale_seconds();
      interfaces::msg::TrackedRigidBody body;
      body.header = array.header;
      body.source_stamp = stamp(state.source_stamp);
      body.object_id = id;
      body.pose.position.x = state.position.x();
      body.pose.position.y = state.position.y();
      body.pose.position.z = state.position.z();
      body.pose.orientation.w = 1;
      body.twist.linear.x = state.velocity.x();
      body.twist.linear.y = state.velocity.y();
      body.twist.linear.z = state.velocity.z();
      body.accel.linear.x = state.acceleration.x();
      body.accel.linear.y = state.acceleration.y();
      body.accel.linear.z = state.acceleration.z();
      for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c) body.position_covariance[r * 3 + c] = state.covariance(r, c);
      body.valid = state.valid;
      array.bodies.push_back(body);
    }
    publisher_->publish(array);
  }
  std::string world_frame_;
  double depth_sigma_{}, pixel_sigma_{};
  int minimum_pixels_{};
  double maximum_speed_{};
  MultiTargetTracker tracker_;
  motion::PandaKinematics kinematics_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  message_filters::Subscriber<Image> rgb_, depth_;
  message_filters::Subscriber<Info> info_;
  std::shared_ptr<message_filters::Synchronizer<Policy>> synchronizer_;
  rclcpp::Subscription<interfaces::msg::GraspContact>::SharedPtr
      contact_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_subscription_;
  rclcpp::Publisher<interfaces::msg::TrackedRigidBodyArray>::SharedPtr
      publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
  message_filters::Subscriber<Image> secondary_rgb_, secondary_depth_;
  message_filters::Subscriber<Info> secondary_info_;
  std::shared_ptr<message_filters::Synchronizer<Policy>> secondary_synchronizer_;
  std::unordered_map<std::string, double> last_accepted_source_;
  bool secondary_enabled_{};
  bool attached_{}, bilateral_contact_{};
  std::optional<double> contact_start_stamp_, last_measurement_stamp_, attached_stamp_;
  std::optional<Eigen::Vector3d> last_measurement_position_, hand_to_object_;
  std::optional<TrackedState> attached_state_;
  Eigen::Vector3d attached_velocity_{Eigen::Vector3d::Zero()};
};
}  // namespace perception

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<perception::DetectorNode>());
  rclcpp::shutdown();
  return 0;
}
