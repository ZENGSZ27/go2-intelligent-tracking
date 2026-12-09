#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "go2_control/tracking_controller.hpp"
#include "go2_interfaces/msg/behavior_state.hpp"
#include "go2_interfaces/msg/target_state.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"

namespace go2_control {

class TrackingControllerNode : public rclcpp::Node {
 public:
  TrackingControllerNode() : Node("tracking_controller_node") {
    target_topic_ = declare_parameter<std::string>("target_topic", "/perception/target");
    predicted_target_topic_ =
        declare_parameter<std::string>("predicted_target_topic", "/behavior/predicted_target");
    behavior_state_topic_ =
        declare_parameter<std::string>("behavior_state_topic", "/behavior/state");
    odom_topic_ = declare_parameter<std::string>("odom_topic", "/odom");
    output_topic_ = declare_parameter<std::string>("output_topic", "/tracking/cmd_vel");

    control_rate_hz_ = std::clamp(declare_parameter<double>("control_rate_hz", 30.0), 10.0, 100.0);

    TrackingControllerConfig cfg;
    cfg.d_ref = declare_parameter<double>("d_ref", 1.20);
    cfg.distance_deadzone_m = declare_parameter<double>("distance_deadzone_m", 0.12);
    cfg.kp_dist = declare_parameter<double>("kp_dist", 0.85);
    cfg.ki_dist = declare_parameter<double>("ki_dist", 0.12);
    cfg.kd_dist = declare_parameter<double>("kd_dist", 0.18);
    cfg.integral_max_dist = declare_parameter<double>("integral_max_dist", 0.25);
    cfg.deriv_tau_dist = declare_parameter<double>("deriv_tau_dist", 0.10);
    cfg.kff_vx = declare_parameter<double>("kff_vx", 0.70);
    cfg.max_ff_vx = declare_parameter<double>("max_ff_vx", 0.35);
    cfg.ff_deadband_mps = declare_parameter<double>("ff_deadband_mps", 0.03);
    cfg.min_distance_m = declare_parameter<double>("min_distance_m", 0.20);
    cfg.max_distance_m = declare_parameter<double>("max_distance_m", 25.0);

    cfg.bearing_deadzone_rad = declare_parameter<double>("bearing_deadzone_rad", 0.03);
    cfg.kp_yaw = declare_parameter<double>("kp_yaw", 1.35);
    cfg.kd_yaw = declare_parameter<double>("kd_yaw", 0.12);
    cfg.deriv_tau_yaw = declare_parameter<double>("deriv_tau_yaw", 0.08);
    cfg.kff_yaw = declare_parameter<double>("kff_yaw", 0.50);
    cfg.max_ff_yaw = declare_parameter<double>("max_ff_yaw", 0.40);
    cfg.min_ff_distance_m = declare_parameter<double>("min_ff_distance_m", 0.45);

    cfg.enable_strafe_coupling = declare_parameter<bool>("enable_strafe_coupling", true);
    cfg.k_strafe_bearing = declare_parameter<double>("k_strafe_bearing", 0.18);
    cfg.k_strafe_vel = declare_parameter<double>("k_strafe_vel", 0.30);
    cfg.strafe_min_bearing_rad = declare_parameter<double>("strafe_min_bearing_rad", 0.15);

    cfg.bearing_slow_start_rad = declare_parameter<double>("bearing_slow_start_rad", 0.25);
    cfg.bearing_stop_linear_rad = declare_parameter<double>("bearing_stop_linear_rad", 0.95);
    cfg.bearing_min_linear_scale = declare_parameter<double>("bearing_min_linear_scale", 0.15);
    cfg.uncertain_distance_stop_linear =
        declare_parameter<bool>("uncertain_distance_stop_linear", true);
    cfg.uncertain_distance_max_vx = declare_parameter<double>("uncertain_distance_max_vx", 0.0);
    cfg.uncertain_distance_yaw_scale =
        declare_parameter<double>("uncertain_distance_yaw_scale", 0.80);

    cfg.occlusion_decay_rate = declare_parameter<double>("occlusion_decay_rate", 0.50);
    cfg.occlusion_min_scale = declare_parameter<double>("occlusion_min_scale", 0.0);
    cfg.max_occlusion_predict_sec = declare_parameter<double>("max_occlusion_predict_sec", 1.50);
    cfg.occlusion_max_vx = declare_parameter<double>("occlusion_max_vx", 0.25);
    cfg.search_angular_vel = declare_parameter<double>("search_angular_vel", 0.45);

    cfg.target_timeout_sec = declare_parameter<double>("target_timeout_sec", 0.50);
    cfg.behavior_timeout_sec = declare_parameter<double>("behavior_timeout_sec", 0.60);
    cfg.require_behavior_state = declare_parameter<bool>("require_behavior_state", true);
    cfg.vx_min = declare_parameter<double>("vx_min", -0.25);
    cfg.vx_max = declare_parameter<double>("vx_max", 0.42);
    cfg.vy_max = declare_parameter<double>("vy_max", 0.20);
    cfg.wz_max = declare_parameter<double>("wz_max", 0.75);

    controller_ = std::make_unique<TrackingController>(cfg);

    const auto cmd_qos = rclcpp::QoS(5).reliable().durability_volatile();
    const auto state_qos = rclcpp::QoS(10).reliable().durability_volatile();

    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>(output_topic_, cmd_qos);

    target_sub_ = create_subscription<go2_interfaces::msg::TargetState>(
        target_topic_, cmd_qos,
        std::bind(&TrackingControllerNode::targetCallback, this, std::placeholders::_1));

    if (!predicted_target_topic_.empty() && predicted_target_topic_ != target_topic_) {
      predicted_target_sub_ = create_subscription<go2_interfaces::msg::TargetState>(
          predicted_target_topic_, cmd_qos,
          std::bind(&TrackingControllerNode::predictedTargetCallback, this, std::placeholders::_1));
    }

    behavior_sub_ = create_subscription<go2_interfaces::msg::BehaviorState>(
        behavior_state_topic_, state_qos,
        std::bind(&TrackingControllerNode::behaviorCallback, this, std::placeholders::_1));

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        odom_topic_, state_qos,
        std::bind(&TrackingControllerNode::odomCallback, this, std::placeholders::_1));

    const auto period = std::chrono::duration<double>(1.0 / control_rate_hz_);
    timer_ = create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(period),
        std::bind(&TrackingControllerNode::controlStep, this));

    last_step_steady_ = std::chrono::steady_clock::now();

    RCLCPP_INFO(
        get_logger(),
        "tracking_controller_node started @ %.1fHz: target=%s, behavior=%s -> %s (d_ref=%.2fm, dz=%.2fm)",
        control_rate_hz_, target_topic_.c_str(), behavior_state_topic_.c_str(),
        output_topic_.c_str(), cfg.d_ref, cfg.distance_deadzone_m);
  }

 private:
  static TargetInput toTargetInput(const go2_interfaces::msg::TargetState& msg) {
    TargetInput t;
    t.valid = true;
    t.target_id = msg.target_id;
    t.distance = msg.distance;
    t.bearing = msg.bearing;
    t.vel_x = msg.velocity.x;
    t.vel_y = msg.velocity.y;
    t.distance_valid = msg.distance_valid;
    t.tracking_status = msg.tracking_status;
    t.age_sec = 0.0;
    return t;
  }

  void targetCallback(const go2_interfaces::msg::TargetState::ConstSharedPtr msg) {
    last_target_ = toTargetInput(*msg);
    last_target_steady_ = std::chrono::steady_clock::now();
    has_target_ = true;
    // Consume a fresh estimate immediately. The timer remains the watchdog
    // heartbeat; an unrelated timer phase must not delay restart response.
    controlStep();
  }

  void predictedTargetCallback(const go2_interfaces::msg::TargetState::ConstSharedPtr msg) {
    last_predicted_target_ = toTargetInput(*msg);
    last_predicted_steady_ = std::chrono::steady_clock::now();
    has_predicted_target_ = true;
  }

  void behaviorCallback(const go2_interfaces::msg::BehaviorState::ConstSharedPtr msg) {
    last_behavior_.valid = true;
    last_behavior_.state = msg->state;
    last_behavior_.locked_target_id = msg->locked_target_id;
    last_behavior_.target_distance = msg->target_distance;
    last_behavior_.target_bearing = msg->target_bearing;
    last_behavior_.state_elapsed_sec = msg->state_elapsed_sec;
    last_behavior_steady_ = std::chrono::steady_clock::now();
    has_behavior_ = true;
    // Apply both operator stops and authorized resumes through the same gates.
    controlStep();
  }

  void odomCallback(const nav_msgs::msg::Odometry::ConstSharedPtr msg) {
    last_odom_.valid = true;
    last_odom_.vx = TrackingController::sanitize(msg->twist.twist.linear.x);
    last_odom_.vy = TrackingController::sanitize(msg->twist.twist.linear.y);
    last_odom_.wz = TrackingController::sanitize(msg->twist.twist.angular.z);
    has_odom_ = true;
  }

  void controlStep() {
    const auto now = std::chrono::steady_clock::now();
    double dt = std::chrono::duration<double>(now - last_step_steady_).count();
    last_step_steady_ = now;
    if (dt <= 0.0 || dt > 0.25) {
      dt = 1.0 / control_rate_hz_;
    }

    BehaviorInput behavior = last_behavior_;
    if (has_behavior_) {
      behavior.age_sec = std::chrono::duration<double>(now - last_behavior_steady_).count();
    } else {
      behavior.valid = false;
      behavior.age_sec = 999.0;
    }

    TargetInput target = last_target_;
    if (has_target_) {
      target.age_sec = std::chrono::duration<double>(now - last_target_steady_).count();
    } else {
      target.valid = false;
      target.age_sec = 999.0;
    }

    if (behavior.valid &&
        behavior.state == behavior_state::STATE_OCCLUDED_PREDICT &&
        has_predicted_target_) {
      const double pred_age =
          std::chrono::duration<double>(now - last_predicted_steady_).count();
      const bool target_missing =
          !target.valid ||
          (target.age_sec > controller_->config().target_timeout_sec) ||
          (target.tracking_status == target_status::STATUS_LOST) ||
          (target.tracking_status == target_status::STATUS_NONE);
      if (target_missing || pred_age < target.age_sec) {
        target = last_predicted_target_;
        target.age_sec = pred_age;
      }
    }

    OdomInput odom = last_odom_;
    odom.valid = has_odom_;

    const TrackingStepResult res = controller_->step(target, behavior, odom, dt);

    geometry_msgs::msg::Twist cmd_msg;
    cmd_msg.linear.x = res.cmd.vx;
    cmd_msg.linear.y = res.cmd.vy;
    cmd_msg.angular.z = res.cmd.wz;
    cmd_pub_->publish(cmd_msg);

    if (res.mode_label != last_mode_label_) {
      last_mode_label_ = res.mode_label;
      RCLCPP_INFO(
          get_logger(),
          "Controller mode -> %s (err_d=%.2fm, err_theta=%.2frad, cmd=[%.2f, %.2f, %.2f])",
          res.mode_label.c_str(), res.distance_error_m, res.bearing_error_rad,
          res.cmd.vx, res.cmd.vy, res.cmd.wz);
    }
  }

  std::string target_topic_;
  std::string predicted_target_topic_;
  std::string behavior_state_topic_;
  std::string odom_topic_;
  std::string output_topic_;
  double control_rate_hz_{30.0};

  std::unique_ptr<TrackingController> controller_;

  TargetInput last_target_;
  TargetInput last_predicted_target_;
  BehaviorInput last_behavior_;
  OdomInput last_odom_;
  bool has_target_{false};
  bool has_predicted_target_{false};
  bool has_behavior_{false};
  bool has_odom_{false};

  std::chrono::steady_clock::time_point last_target_steady_;
  std::chrono::steady_clock::time_point last_predicted_steady_;
  std::chrono::steady_clock::time_point last_behavior_steady_;
  std::chrono::steady_clock::time_point last_step_steady_;
  std::string last_mode_label_;

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Subscription<go2_interfaces::msg::TargetState>::SharedPtr target_sub_;
  rclcpp::Subscription<go2_interfaces::msg::TargetState>::SharedPtr predicted_target_sub_;
  rclcpp::Subscription<go2_interfaces::msg::BehaviorState>::SharedPtr behavior_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace go2_control

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<go2_control::TrackingControllerNode>());
  rclcpp::shutdown();
  return 0;
}
