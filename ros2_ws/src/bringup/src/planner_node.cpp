#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <control_msgs/action/parallel_gripper_command.hpp>
#include <controller_manager_msgs/srv/list_controllers.hpp>
#include <controller_manager_msgs/srv/list_hardware_components.hpp>
#include <cstdint>
#include <interfaces/msg/grasp_contact.hpp>
#include <interfaces/msg/tracked_rigid_body_array.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <rclcpp/create_timer.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <set>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <string>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <utility>
#include <vector>

#include "motion/planner.hpp"
#include "bringup/planner_helpers.hpp"
#include "bringup/state_provider.hpp"
#include "core/command_adapter.hpp"
#include "core/fsm.hpp"
#include "core/grasp.hpp"
#include "core/reference.hpp"
#include "core/safety.hpp"

namespace bringup {
namespace {

motion::PlannerConfig planner_config(
    const core::AppConfig &config) {
  motion::PlannerConfig result;
  result.time_step = config.simulation.planner_dt;
  result.body_radius = config.fabrics.link_radius;
  result.hand_radius = config.fabrics.normal_hand_radius;
  result.payload_hand_radius = config.fabrics.payload_hand_radius;
  result.minimum_clearance = config.safety.minimum_clearance;
  result.dynamic_obstacle_buffer = config.fabrics.dynamic_obstacle_buffer;
  result.table_hand_radius = config.fabrics.table_hand_radius;
  result.velocity_limits = config.robot.velocity_limits;
  result.joint_limits = config.robot.joint_soft_limits;
  result.collision_links = config.fabrics.collision_links;
  return result;
}

motion::LeafParameters leaf_parameters(
    const core::AppConfig &config) {
  motion::LeafParameters result;
  result.collision_finsler_gain = config.fabrics.collision_finsler_gain;
  result.attractor_potential_gain = config.fabrics.attractor_potential_gain;
  result.damper_beta_gain = config.fabrics.damper_beta_gain;
  return result;
}

bool table_protection(const core::PickPlacePhase phase) {
  using Phase = core::PickPlacePhase;
  return phase == Phase::kTransfer || phase == Phase::kLower || phase == Phase::kRelease ||
         phase == Phase::kRetreat;
}

}  // namespace

class PlannerNode final : public rclcpp::Node {
 public:
  using Gripper = control_msgs::action::ParallelGripperCommand;

  PlannerNode() : Node("dynamic_fabrics_planner") {
    const auto config_path =
        declare_parameter<std::string>("config_path", "configs/demo.yaml");
    wrench_abort_newtons_ = declare_parameter("wrench_abort_newtons", 35.0);
    joint_max_age_ = declare_parameter("joint_max_age", 0.05);
    control_plane_max_age_ = declare_parameter("control_plane_max_age", 1.5);
    required_controller_names_ = declare_parameter<std::vector<std::string>>(
        "required_controllers", {"arm_controller", "gripper_controller"});
    required_hardware_names_ = declare_parameter<std::vector<std::string>>(
        "required_hardware_components", {"PandaSystem"});
    const double rate = declare_parameter("planner_rate_hz", 200.0);
    if (!std::isfinite(rate) || rate != 200.0) {
      throw std::invalid_argument("the validated planner rate is 200 Hz");
    }
    if (!std::isfinite(wrench_abort_newtons_) || wrench_abort_newtons_ <= 0. ||
        !std::isfinite(joint_max_age_) || joint_max_age_ <= 0. ||
        !std::isfinite(control_plane_max_age_) || control_plane_max_age_ <= 0.) {
      throw std::invalid_argument("planner sensor limits must be finite and positive");
    }
    if (required_controller_names_.empty() || required_hardware_names_.empty() ||
        std::set<std::string>(required_controller_names_.begin(), required_controller_names_.end())
                .size() != required_controller_names_.size() ||
        std::set<std::string>(required_hardware_names_.begin(), required_hardware_names_.end())
                .size() != required_hardware_names_.size()) {
      throw std::invalid_argument("control-plane requirements must be unique and non-empty");
    }
    dt_ = 1. / rate;
    config_ = core::load_config(config_path);
    provider_ = std::make_unique<StateProvider>(config_);
    fabric_ = std::make_unique<motion::FabricPlanner>(planner_config(config_),
                                                                   leaf_parameters(config_));
    reference_ =
        std::make_unique<core::InterceptReferenceGenerator>(config_);
    fsm_ = std::make_unique<core::PickPlaceFsm>(config_);
    grasp_ = std::make_unique<core::GraspManager>(config_);
    safety_ = std::make_unique<core::SafetySupervisor>(config_);

    const auto command_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable();
    const auto sensor_qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort();
    arm_publisher_ = create_publisher<trajectory_msgs::msg::JointTrajectory>(
        "/arm_controller/joint_trajectory", command_qos);
    phase_publisher_ = create_publisher<std_msgs::msg::String>("/pick_place/phase", 5);
    safety_publisher_ = create_publisher<std_msgs::msg::String>("/pick_place/safety_status", 5);
    clearance_publisher_ =
        create_publisher<std_msgs::msg::Float64>("/pick_place/minimum_clearance", 5);
    gripper_client_ = rclcpp_action::create_client<Gripper>(shared_node_handle(),
                                                            "/gripper_controller/gripper_cmd");
    controller_client_ = create_client<controller_manager_msgs::srv::ListControllers>(
        "/controller_manager/list_controllers");
    hardware_client_ = create_client<controller_manager_msgs::srv::ListHardwareComponents>(
        "/controller_manager/list_hardware_components");

    joint_subscription_ = create_subscription<sensor_msgs::msg::JointState>(
        "/joint_states", sensor_qos, [this](sensor_msgs::msg::JointState::ConstSharedPtr message) {
          provider_->accept(*message);
        });
    body_subscription_ =
        create_subscription<interfaces::msg::TrackedRigidBodyArray>(
            "/tracked_bodies", rclcpp::QoS(rclcpp::KeepLast(5)).reliable(),
            [this](
                interfaces::msg::TrackedRigidBodyArray::ConstSharedPtr message) {
              provider_->accept(*message);
            });
    contact_subscription_ = create_subscription<interfaces::msg::GraspContact>(
        "/grasp_contact", sensor_qos,
        [this](interfaces::msg::GraspContact::ConstSharedPtr message) {
          provider_->accept(*message);
        });
    wrench_subscription_ = create_subscription<geometry_msgs::msg::WrenchStamped>(
        "/wrist/force_torque", sensor_qos,
        [this](geometry_msgs::msg::WrenchStamped::ConstSharedPtr message) {
          provider_->accept(*message);
        });
    collision_subscription_ = create_subscription<std_msgs::msg::Bool>(
        "/robot_collision", sensor_qos, [this](std_msgs::msg::Bool::ConstSharedPtr message) {
          provider_->accept_collision(*message);
        });
    reset_service_ = create_service<std_srvs::srv::Trigger>(
        "/pick_place/reset_abort",
        [this](const std_srvs::srv::Trigger::Request::SharedPtr,
               std_srvs::srv::Trigger::Response::SharedPtr response) { reset(response); });
    control_timer_ =
        create_wall_timer(std::chrono::milliseconds(500), [this] { query_control_plane(); });
    planner_timer_ =
        rclcpp::create_timer(this, get_clock(), std::chrono::milliseconds(5), [this] { plan(); });
  }

 private:
  rclcpp::Node::SharedPtr shared_node_handle() {
    return std::shared_ptr<rclcpp::Node>(this, [](rclcpp::Node *) {});
  }

  void query_control_plane() {
    const bool controller_ready = controller_client_->service_is_ready();
    const bool hardware_ready = hardware_client_->service_is_ready();
    bool request_controllers = false, request_hardware = false;
    std::uint64_t generation = 0;
    {
      std::lock_guard<std::mutex> lock(control_mutex_);
      if (!controller_ready || !hardware_ready) {
        controllers_.clear();
        hardware_.clear();
        controllers_observed_at_.reset();
        hardware_observed_at_.reset();
        controller_request_pending_ = false;
        hardware_request_pending_ = false;
        ++control_generation_;
      }
      generation = control_generation_;
      if (controller_ready && !controller_request_pending_) {
        controller_request_pending_ = true;
        request_controllers = true;
      }
      if (hardware_ready && !hardware_request_pending_) {
        hardware_request_pending_ = true;
        request_hardware = true;
      }
    }
    if (request_controllers) {
      controller_client_->async_send_request(
          std::make_shared<controller_manager_msgs::srv::ListControllers::Request>(),
          [this, generation](
              rclcpp::Client<controller_manager_msgs::srv::ListControllers>::SharedFuture future) {
            auto values = controller_states(*future.get());
            std::lock_guard<std::mutex> lock(control_mutex_);
            controller_request_pending_ = false;
            if (generation == control_generation_ && controller_client_->service_is_ready()) {
              controllers_ = std::move(values);
              controllers_observed_at_ = steady_seconds();
            }
          });
    }
    if (request_hardware) {
      hardware_client_->async_send_request(
          std::make_shared<controller_manager_msgs::srv::ListHardwareComponents::Request>(),
          [this, generation](
              rclcpp::Client<controller_manager_msgs::srv::ListHardwareComponents>::SharedFuture
                  future) {
            auto values = hardware_states(*future.get());
            std::lock_guard<std::mutex> lock(control_mutex_);
            hardware_request_pending_ = false;
            if (generation == control_generation_ && hardware_client_->service_is_ready()) {
              hardware_ = std::move(values);
              hardware_observed_at_ = steady_seconds();
            }
          });
    }
  }

  bool control_ready() const {
    std::lock_guard<std::mutex> lock(control_mutex_);
    return controller_client_->service_is_ready() && hardware_client_->service_is_ready() &&
           gripper_client_->action_server_is_ready() &&
           control_plane_is_ready(controllers_, hardware_, required_controller_names_,
                                  required_hardware_names_, steady_seconds(),
                                  controllers_observed_at_, hardware_observed_at_,
                                  control_plane_max_age_);
  }

  static double steady_seconds() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch())
        .count();
  }

  void reset(const std_srvs::srv::Trigger::Response::SharedPtr &response) {
    if (!provider_->clear_latched_faults()) {
      response->success = false;
      response->message = "physical fault is still asserted or wrench has not recovered";
      return;
    }
    abort_latched_ = false;
    abort_reason_ = "ABORT";
    hold_published_ = false;
    last_gripper_target_.reset();
    arm_target_.reset();
    last_control_time_.reset();
    last_snapshot_.reset();
    fabric_->reset();
    reference_->reset();
    fsm_->reset();
    grasp_->reset();
    safety_->reset();
    response->success = true;
    response->message = "planner reset";
  }

  void publish_phase(core::PickPlacePhase phase) {
    std_msgs::msg::String message;
    message.data = core::to_string(phase);
    phase_publisher_->publish(message);
  }

  void publish_safety(const std::string &status) {
    std_msgs::msg::String message;
    message.data = status;
    safety_publisher_->publish(message);
  }

  void hold(const std::string &reason,
            const std::optional<core::WorldSnapshot> &snapshot) {
    last_control_time_.reset();
    fsm_->interrupt_dwell();
    if (snapshot && !hold_published_) {
      arm_publisher_->publish(build_short_trajectory(
          snapshot->robot.q, motion::JointVector::Zero(), dt_,
          config_.robot.velocity_limits, config_.robot.joint_soft_limits, .02));
      arm_target_ = snapshot->robot.q;
      hold_published_ = true;
    }
    publish_safety("HOLD:" + reason);
  }

  void stop_for_abort(const std::string &reason,
                      const std::optional<core::WorldSnapshot> &snapshot) {
    hold(reason, snapshot);
    publish_safety("ABORT:" + reason);
    publish_phase(core::PickPlacePhase::kAbort);
  }

  void command_gripper(double total_width) {
    if (last_gripper_target_ && std::abs(total_width - *last_gripper_target_) < 1e-5) return;
    if (!gripper_client_->action_server_is_ready()) return;
    Gripper::Goal goal;
    goal.command.name = {"panda_finger_joint1"};
    goal.command.position = {.5 * total_width};
    goal.command.effort = {20.};
    static_cast<void>(gripper_client_->async_send_goal(goal));
    last_gripper_target_ = total_width;
  }

  void plan() {
    std::optional<core::WorldSnapshot> snapshot;
    if (provider_->collision_latched()) {
      abort_latched_ = true;
      abort_reason_ = "ROBOT_COLLISION";
    } else if (provider_->invalid_sensor_latched()) {
      abort_latched_ = true;
      abort_reason_ = "INVALID_SENSOR_DATA";
    }
    if (abort_latched_) {
      stop_for_abort(abort_reason_, last_snapshot_);
      return;
    }
    try {
      snapshot = provider_->read(now().seconds(), joint_max_age_);
    } catch (const InvalidStateData &error) {
      abort_latched_ = true;
      abort_reason_ = std::string("INVALID_SENSOR_DATA:") + error.what();
      stop_for_abort(abort_reason_, last_snapshot_);
      return;
    } catch (const StateUnavailable &error) {
      hold(error.what(), select_hold_snapshot(snapshot, last_snapshot_));
      return;
    } catch (const std::exception &error) {
      abort_latched_ = true;
      abort_reason_ = std::string("STATE_ERROR:") + error.what();
      stop_for_abort(abort_reason_, last_snapshot_);
      return;
    }
    last_snapshot_ = snapshot;
    std_msgs::msg::Float64 clearance;
    clearance.data = snapshot->contacts.minimum_clearance;
    clearance_publisher_->publish(clearance);
    if (provider_->wrench_norm() > wrench_abort_newtons_) {
      abort_latched_ = true;
      abort_reason_ = "WRENCH_ABORT";
    }
    if (snapshot->contacts.forbidden_contact) {
      abort_latched_ = true;
      abort_reason_ = "ROBOT_COLLISION";
    }
    if (abort_latched_) {
      stop_for_abort(abort_reason_, snapshot);
      return;
    }
    if (!control_ready()) {
      hold("CONTROL_PLANE_NOT_ACTIVE", snapshot);
      return;
    }
    try {
      const auto elapsed = elapsed_control_step(snapshot->time, dt_, last_control_time_);
      if (!elapsed) return;
      // Do not integrate across a missed-control interval or sensor HOLD.
      if (*elapsed > joint_max_age_) {
        hold("CONTROL_STEP_GAP", snapshot);
        return;
      }
      const double control_dt = *elapsed;
      using Phase = core::PickPlacePhase;
      if (!snapshot->object.valid) {
        hold("STALE_OBJECT", snapshot);
        publish_phase(fsm_->phase());
        return;
      }
      const auto directive = fsm_->update(*snapshot);
      publish_phase(directive.phase);
      if (directive.phase == core::PickPlacePhase::kAbort) {
        abort_latched_ = true;
        abort_reason_ = "FSM_ABORT";
        hold(abort_reason_, snapshot);
        return;
      }
      if (directive.phase == core::PickPlacePhase::kSuccess) {
        hold(core::to_string(directive.phase), snapshot);
        return;
      }
      const auto obstacles = extract_obstacles(*snapshot, config_.dynamic_obstacles.radius);
      const auto reference = reference_->update(*snapshot, directive.phase, control_dt);
      motion::PlannerInput input;
      input.q = snapshot->robot.q;
      input.qdot = snapshot->robot.qdot;
      input.reference = reference;
      input.obstacles = obstacles;
      input.payload_attached = directive.payload_attached;
      input.table_protection = table_protection(directive.phase);
      const auto proposed = fabric_->compute(input).velocity;
      const auto safe = safety_->filter(*snapshot, proposed);
      if (safe.abort) {
        abort_reason_ = safe.reason.empty() ? "SAFETY_ABORT" : safe.reason;
        abort_latched_ = safety_stop_requires_reset(safe.reason);
        hold(abort_reason_, snapshot);
        return;
      }
      static_cast<void>(grasp_->update(*snapshot, directive));
      if (!arm_target_) arm_target_ = snapshot->robot.q;
      arm_target_ = core::integrate_arm_target(
          *arm_target_, snapshot->robot.q, safe.qdot_command, dt_, config_.robot.joint_soft_limits);
      const auto trajectory = build_short_trajectory(
          *arm_target_, motion::JointVector::Zero(), control_dt,
          config_.robot.velocity_limits, config_.robot.joint_soft_limits, .02);
      arm_publisher_->publish(trajectory);
      command_gripper(directive.gripper_target);
      hold_published_ = false;
      publish_safety("ACTIVE");
    } catch (const std::exception &error) {
      abort_latched_ = true;
      abort_reason_ = std::string("PLANNER_ERROR:") + error.what();
      hold(abort_reason_, snapshot);
    }
  }

  core::AppConfig config_;
  std::optional<double> last_control_time_;
  double wrench_abort_newtons_{35.}, joint_max_age_{.05};
  double control_plane_max_age_{1.5}, dt_{.005};
  std::unique_ptr<StateProvider> provider_;
  std::unique_ptr<motion::FabricPlanner> fabric_;
  std::unique_ptr<core::InterceptReferenceGenerator> reference_;
  std::unique_ptr<core::PickPlaceFsm> fsm_;
  std::unique_ptr<core::GraspManager> grasp_;
  std::unique_ptr<core::SafetySupervisor> safety_;
  bool abort_latched_{false}, hold_published_{false};
  std::string abort_reason_{"ABORT"};
  std::optional<double> last_gripper_target_;
  std::optional<motion::JointVector> arm_target_;
  std::optional<core::WorldSnapshot> last_snapshot_;
  mutable std::mutex control_mutex_;
  std::vector<NamedState> controllers_, hardware_;
  std::vector<std::string> required_controller_names_, required_hardware_names_;
  std::optional<double> controllers_observed_at_, hardware_observed_at_;
  bool controller_request_pending_{false}, hardware_request_pending_{false};
  std::uint64_t control_generation_{0};
  rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr arm_publisher_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr phase_publisher_, safety_publisher_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr clearance_publisher_;
  rclcpp_action::Client<Gripper>::SharedPtr gripper_client_;
  rclcpp::Client<controller_manager_msgs::srv::ListControllers>::SharedPtr controller_client_;
  rclcpp::Client<controller_manager_msgs::srv::ListHardwareComponents>::SharedPtr hardware_client_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_subscription_;
  rclcpp::Subscription<interfaces::msg::TrackedRigidBodyArray>::SharedPtr
      body_subscription_;
  rclcpp::Subscription<interfaces::msg::GraspContact>::SharedPtr
      contact_subscription_;
  rclcpp::Subscription<geometry_msgs::msg::WrenchStamped>::SharedPtr wrench_subscription_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr collision_subscription_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_service_;
  rclcpp::TimerBase::SharedPtr control_timer_, planner_timer_;
};

}  // namespace bringup

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<bringup::PlannerNode>());
  } catch (const std::exception &error) {
    RCLCPP_FATAL(rclcpp::get_logger("dynamic_fabrics_planner"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
