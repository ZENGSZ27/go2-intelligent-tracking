#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <memory>
#include <sstream>
#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "go2_interfaces/msg/safety_status.hpp"
#include "go2_simulation/motion_smoother.hpp"
#include "go2_simulation/velocity_feedback.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

namespace go2_simulation {

class SimMotionAdapterNode : public rclcpp::Node {
 public:
  SimMotionAdapterNode() : Node("sim_motion_adapter") {
    sim_mode_ = declare_parameter<std::string>("sim_mode", "quadruped");
    input_topic_ = declare_parameter<std::string>("input_topic", "/go2/cmd_vel_backend");
    fallback_cmd_topic_ = declare_parameter<std::string>("fallback_cmd_topic", "/cmd_vel");
    accept_cmd_vel_fallback_ = declare_parameter<bool>("accept_cmd_vel_fallback", true);
    backend_priority_window_sec_ =
        declare_parameter<double>("backend_priority_window_sec", 0.50);

    const std::string default_out =
        (sim_mode_ == "kinematic") ? "/cmd_vel_planar" : "/cmd_vel/smooth";
    output_topic_ = declare_parameter<std::string>("output_topic", default_out);
    if (output_topic_.empty()) {
      output_topic_ = default_out;
    }

    odom_topic_ = declare_parameter<std::string>("odom_topic", "/odom");
    safety_status_topic_ =
        declare_parameter<std::string>("safety_status_topic", "/safety/status");
    diagnostics_topic_ =
        declare_parameter<std::string>("diagnostics_topic", "/sim/motion_diagnostics");

    control_rate_hz_ = declare_parameter<double>("control_rate_hz", 50.0);
    diagnostics_rate_hz_ = declare_parameter<double>("diagnostics_rate_hz", 10.0);
    cmd_timeout_sec_ = declare_parameter<double>("cmd_timeout_sec", 0.25);
    require_safety_status_ = declare_parameter<bool>("require_safety_status", false);
    safety_timeout_sec_ = declare_parameter<double>("safety_timeout_sec", 0.50);

    MotionSmootherConfig cfg;
    cfg.deadband_eps = declare_parameter<double>("deadband_eps", 0.005);
    cfg.vx_min = declare_parameter<double>("vx_min", -0.25);
    cfg.vx_max = declare_parameter<double>("vx_max", 0.42);
    cfg.vy_max = declare_parameter<double>("vy_max", 0.20);
    cfg.wz_max = declare_parameter<double>("wz_max", 0.75);
    cfg.rot_coupling_weight = declare_parameter<double>("rot_coupling_weight", 0.35);

    cfg.turn_arc_min_linear_ratio =
        declare_parameter<double>("turn_arc_min_linear_ratio", 0.90);
    cfg.turn_arc_gain = declare_parameter<double>("turn_arc_gain", 0.8);
    cfg.turn_arc_floor_vx = declare_parameter<double>("turn_arc_floor_vx", 0.05);
    quadruped_linear_gain_ = declare_parameter<double>("quadruped_linear_gain", 1.08);
    quadruped_linear_cap_ = declare_parameter<double>("quadruped_linear_cap", 0.48);
    quadruped_angular_gain_ = declare_parameter<double>("quadruped_angular_gain", 1.30);
    quadruped_angular_cap_ = declare_parameter<double>("quadruped_angular_cap", 0.65);
    quadruped_angular_kp_ = declare_parameter<double>("quadruped_angular_kp", 0.40);
    quadruped_angular_ki_ = declare_parameter<double>("quadruped_angular_ki", 0.65);
    quadruped_angular_trim_cap_ = declare_parameter<double>("quadruped_angular_trim_cap", 0.28);
    quadruped_feedback_lpf_tau_sec_ =
        declare_parameter<double>("quadruped_feedback_lpf_tau_sec", 0.35);
    quadruped_odom_timeout_sec_ = declare_parameter<double>("quadruped_odom_timeout_sec", 0.50);
    VelocityFeedbackConfig velocity_feedback_cfg;
    velocity_feedback_cfg.feedforward_gain = quadruped_linear_gain_;
    velocity_feedback_cfg.output_limit = quadruped_linear_cap_;
    velocity_feedback_cfg.kp = declare_parameter<double>("quadruped_linear_kp", 0.50);
    velocity_feedback_cfg.ki = declare_parameter<double>("quadruped_linear_ki", 1.0);
    velocity_feedback_cfg.trim_limit = declare_parameter<double>("quadruped_linear_trim_cap", 0.18);
    linear_feedback_ = std::make_unique<VelocityFeedback>(velocity_feedback_cfg);

    cfg.vx_axis.max_accel = declare_parameter<double>("max_accel_vx", 1.10);
    cfg.vx_axis.max_decel = declare_parameter<double>("max_decel_vx", 1.60);
    cfg.vx_axis.max_jerk = declare_parameter<double>("max_jerk_vx", 6.00);

    cfg.vy_axis.max_accel = declare_parameter<double>("max_accel_vy", 0.80);
    cfg.vy_axis.max_decel = declare_parameter<double>("max_decel_vy", 1.20);
    cfg.vy_axis.max_jerk = declare_parameter<double>("max_jerk_vy", 4.50);

    cfg.wz_axis.max_accel = declare_parameter<double>("max_accel_wz", 1.80);
    cfg.wz_axis.max_decel = declare_parameter<double>("max_decel_wz", 2.40);
    cfg.wz_axis.max_jerk = declare_parameter<double>("max_jerk_wz", 10.00);

    cfg.accel_gain = declare_parameter<double>("accel_gain", 9.0);
    cfg.feedforward_gain = declare_parameter<double>("feedforward_gain", 0.75);
    cfg.velocity_snap_eps = declare_parameter<double>("velocity_snap_eps", 0.003);
    cfg.accel_snap_eps = declare_parameter<double>("accel_snap_eps", 0.05);

    smoother_ = std::make_unique<MotionSmoother>(cfg);

    const auto cmd_qos = rclcpp::QoS(rclcpp::KeepLast(5)).reliable();
    const auto state_qos = rclcpp::QoS(rclcpp::KeepLast(10)).reliable();

    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>(output_topic_, cmd_qos);
    diag_pub_ = create_publisher<std_msgs::msg::String>(diagnostics_topic_, state_qos);

    backend_sub_ = create_subscription<geometry_msgs::msg::Twist>(
        input_topic_, cmd_qos,
        std::bind(&SimMotionAdapterNode::backendCmdCallback, this, std::placeholders::_1));

    if (accept_cmd_vel_fallback_ && !fallback_cmd_topic_.empty() &&
        fallback_cmd_topic_ != input_topic_) {
      fallback_sub_ = create_subscription<geometry_msgs::msg::Twist>(
          fallback_cmd_topic_, cmd_qos,
          std::bind(&SimMotionAdapterNode::fallbackCmdCallback, this, std::placeholders::_1));
    }

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        odom_topic_, state_qos,
        std::bind(&SimMotionAdapterNode::odomCallback, this, std::placeholders::_1));

    safety_sub_ = create_subscription<go2_interfaces::msg::SafetyStatus>(
        safety_status_topic_, state_qos,
        std::bind(&SimMotionAdapterNode::safetyCallback, this, std::placeholders::_1));

    const auto period = std::chrono::duration<double>(1.0 / std::max(1.0, control_rate_hz_));
    timer_ = create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(period),
        std::bind(&SimMotionAdapterNode::controlStep, this));

    last_step_steady_ = std::chrono::steady_clock::now();
    last_diag_steady_ = last_step_steady_;

    RCLCPP_INFO(
        get_logger(),
        "sim_motion_adapter started (mode=%s, %.1f Hz): %s (fallback=%s:%s) -> %s",
        sim_mode_.c_str(), control_rate_hz_, input_topic_.c_str(),
        accept_cmd_vel_fallback_ ? "on" : "off", fallback_cmd_topic_.c_str(),
        output_topic_.c_str());
  }

 private:
  void backendCmdCallback(const geometry_msgs::msg::Twist::ConstSharedPtr msg) {
    const auto now_steady = std::chrono::steady_clock::now();
    has_backend_cmd_ = true;
    last_backend_cmd_steady_ = now_steady;
    acceptCommand(msg, now_steady, "backend");
  }

  void fallbackCmdCallback(const geometry_msgs::msg::Twist::ConstSharedPtr msg) {
    const auto now_steady = std::chrono::steady_clock::now();
    if (has_backend_cmd_) {
      const double backend_age =
          std::chrono::duration<double>(now_steady - last_backend_cmd_steady_).count();
      if (backend_age <= backend_priority_window_sec_) {
        return;
      }
    }
    acceptCommand(msg, now_steady, "cmd_vel_fallback");
  }

  void acceptCommand(
      const geometry_msgs::msg::Twist::ConstSharedPtr& msg,
      const std::chrono::steady_clock::time_point& now_steady,
      const std::string& source) {
    active_source_ = source;
    has_cmd_ = true;
    last_cmd_steady_ = now_steady;
    if (estop_latched_ || (require_safety_status_ && !safetyAllowsMotion(now_steady))) {
      raw_target_ = Twist2D{0.0, 0.0, 0.0};
      return;
    }
    raw_target_.vx = MotionSmoother::sanitize(msg->linear.x);
    raw_target_.vy = MotionSmoother::sanitize(msg->linear.y);
    raw_target_.wz = MotionSmoother::sanitize(msg->angular.z);
  }

  void odomCallback(const nav_msgs::msg::Odometry::ConstSharedPtr msg) {
    if (!std::isfinite(msg->twist.twist.linear.x) || !std::isfinite(msg->twist.twist.linear.y)
        || !std::isfinite(msg->twist.twist.angular.z)) {
      has_odom_ = false;
      linear_feedback_->reset();
      return;
    }
    odom_actual_.vx = MotionSmoother::sanitize(msg->twist.twist.linear.x);
    odom_actual_.vy = MotionSmoother::sanitize(msg->twist.twist.linear.y);
    odom_actual_.wz = MotionSmoother::sanitize(msg->twist.twist.angular.z);
    has_odom_ = true;
    last_odom_steady_ = std::chrono::steady_clock::now();
  }

  void safetyCallback(const go2_interfaces::msg::SafetyStatus::ConstSharedPtr msg) {
    last_safety_steady_ = std::chrono::steady_clock::now();
    has_safety_ = true;
    safety_safe_to_move_ = msg->safe_to_move;
    estop_latched_ =
        msg->estop_active ||
        (msg->risk_level == go2_interfaces::msg::SafetyStatus::RISK_ESTOP);
    if (estop_latched_ || !safety_safe_to_move_) {
      raw_target_ = Twist2D{0.0, 0.0, 0.0};
      smoother_->reset();
      linear_feedback_->reset();
      wz_trim_ = odom_wz_lpf_ = 0.0;
      cmd_pub_->publish(geometry_msgs::msg::Twist{});
    }
  }

  bool safetyAllowsMotion(const std::chrono::steady_clock::time_point& now_steady) const {
    if (estop_latched_) {
      return false;
    }
    if (has_safety_) {
      const double age = std::chrono::duration<double>(now_steady - last_safety_steady_).count();
      if (age <= safety_timeout_sec_ && !safety_safe_to_move_) {
        return false;
      }
      if (require_safety_status_ && age > safety_timeout_sec_) {
        return false;
      }
    } else if (require_safety_status_) {
      return false;
    }
    return true;
  }

  void controlStep() {
    const auto now_steady = std::chrono::steady_clock::now();
    double dt = std::chrono::duration<double>(now_steady - last_step_steady_).count();
    last_step_steady_ = now_steady;
    if (dt <= 0.0 || dt > 0.25) {
      dt = 1.0 / std::max(1.0, control_rate_hz_);
    }

    double cmd_age = 999.0;
    bool timed_out = true;
    if (has_cmd_) {
      cmd_age = std::chrono::duration<double>(now_steady - last_cmd_steady_).count();
      timed_out = (cmd_age > cmd_timeout_sec_);
    }

    const bool safety_ok = safetyAllowsMotion(now_steady);
    const bool explicit_stop = raw_target_.vx == 0.0 && raw_target_.vy == 0.0 && raw_target_.wz == 0.0;
    const bool hard_stop = !safety_ok || timed_out || explicit_stop;
    auto smoother_config = smoother_->config();
    // Only the kinematic fallback consumes the final, already shaped safety
    // command. Raw backend input and quadruped gait retain their original path.
    smoother_config.follow_shaped_input =
        sim_mode_ == "kinematic" && active_source_ == "cmd_vel_fallback";
    smoother_->setConfig(smoother_config);
    const bool odom_fresh = has_odom_ &&
        std::chrono::duration<double>(now_steady - last_odom_steady_).count() <= quadruped_odom_timeout_sec_;
    SmootherStepResult res;
    if (hard_stop) {
      raw_target_ = Twist2D{0.0, 0.0, 0.0};
      smoother_->reset();
      linear_feedback_->reset();
      res.output_cmd = Twist2D{0.0, 0.0, 0.0};
    } else {
      res = smoother_->step(raw_target_, dt, timed_out);
    }

    geometry_msgs::msg::Twist out_msg;
    double out_vx = res.output_cmd.vx;
    double out_vy = res.output_cmd.vy;
    double out_wz = res.output_cmd.wz;
    if (sim_mode_ == "quadruped") {
      out_vx = linear_feedback_->step(out_vx, odom_actual_.vx, dt, odom_fresh && !hard_stop);
      out_vy = std::clamp(out_vy * quadruped_linear_gain_, -0.26, 0.26);

      const bool moving =
          (std::abs(res.output_cmd.vx) > 0.03) ||
          (std::abs(res.output_cmd.vy) > 0.03) ||
          (std::abs(res.output_cmd.wz) > 0.03);
      if (!moving || hard_stop || !odom_fresh) {
        odom_wz_lpf_ = 0.0;
        wz_trim_ = 0.0;
        out_wz = std::clamp(
            out_wz * quadruped_angular_gain_,
            -quadruped_angular_cap_, quadruped_angular_cap_);
      } else {
        const double tau = std::max(0.05, quadruped_feedback_lpf_tau_sec_);
        const double alpha = std::clamp(dt / tau, 0.0, 1.0);
        odom_wz_lpf_ += alpha * (odom_actual_.wz - odom_wz_lpf_);

        const double e_wz = res.output_cmd.wz - odom_wz_lpf_;
        const double ff_wz = out_wz * quadruped_angular_gain_;
        const double raw_wz = ff_wz + quadruped_angular_kp_ * e_wz + wz_trim_;
        // Anti-windup: only integrate when output is not saturated in error direction.
        if (std::abs(raw_wz) < quadruped_angular_cap_ || raw_wz * e_wz < 0.0) {
          wz_trim_ = std::clamp(
              wz_trim_ + quadruped_angular_ki_ * e_wz * dt,
              -quadruped_angular_trim_cap_, quadruped_angular_trim_cap_);
        }
        out_wz = std::clamp(
            ff_wz + quadruped_angular_kp_ * e_wz + wz_trim_,
            -quadruped_angular_cap_, quadruped_angular_cap_);
      }
    }
    out_msg.linear.x = out_vx;
    out_msg.linear.y = out_vy;
    out_msg.angular.z = out_wz;
    cmd_pub_->publish(out_msg);

    const double diag_dt =
        std::chrono::duration<double>(now_steady - last_diag_steady_).count();
    if (diag_dt >= (1.0 / std::max(1.0, diagnostics_rate_hz_))) {
      last_diag_steady_ = now_steady;
      std::ostringstream os;
      os << std::fixed << std::setprecision(4)
         << "{"
         << "\"sim_mode\":\"" << sim_mode_ << "\","
         << "\"source\":\"" << active_source_ << "\","
         << "\"output_topic\":\"" << output_topic_ << "\","
         << "\"timed_out\":" << (timed_out ? "true" : "false") << ","
         << "\"estop_latched\":" << (estop_latched_ ? "true" : "false") << ","
         << "\"safety_ok\":" << (safety_ok ? "true" : "false") << ","
         << "\"odom_fresh\":" << (odom_fresh ? "true" : "false") << ","
         << "\"cmd_age_ms\":" << (has_cmd_ ? cmd_age * 1000.0 : -1.0) << ","
         << "\"cmd_out\":{\"vx\":" << res.output_cmd.vx
         << ",\"vy\":" << res.output_cmd.vy << ",\"wz\":" << res.output_cmd.wz << "},"
         << "\"odom_actual\":{\"vx\":" << odom_actual_.vx
         << ",\"vy\":" << odom_actual_.vy << ",\"wz\":" << odom_actual_.wz << "}"
         << "}";
      std_msgs::msg::String diag_msg;
      diag_msg.data = os.str();
      diag_pub_->publish(diag_msg);
    }
  }

  std::string sim_mode_;
  std::string input_topic_;
  std::string fallback_cmd_topic_;
  bool accept_cmd_vel_fallback_{true};
  double backend_priority_window_sec_{0.50};
  std::string output_topic_;
  std::string odom_topic_;
  std::string safety_status_topic_;
  std::string diagnostics_topic_;

  double control_rate_hz_{50.0};
  double diagnostics_rate_hz_{10.0};
  double cmd_timeout_sec_{0.25};
  bool require_safety_status_{false};
  double safety_timeout_sec_{0.50};
  double quadruped_linear_gain_{1.08};
  double quadruped_linear_cap_{0.48};
  double quadruped_angular_gain_{1.30};
  double quadruped_angular_cap_{0.65};
  double quadruped_angular_kp_{0.40};
  double quadruped_angular_ki_{0.65};
  double quadruped_angular_trim_cap_{0.28};
  double quadruped_feedback_lpf_tau_sec_{0.35};
  double quadruped_odom_timeout_sec_{0.50};
  double odom_wz_lpf_{0.0};
  double wz_trim_{0.0};

  std::unique_ptr<MotionSmoother> smoother_;
  std::unique_ptr<VelocityFeedback> linear_feedback_;
  Twist2D raw_target_;
  Twist2D odom_actual_;

  bool has_cmd_{false};
  bool has_backend_cmd_{false};
  bool has_odom_{false};
  bool has_safety_{false};
  bool estop_latched_{false};
  bool safety_safe_to_move_{true};
  std::string active_source_{"none"};

  std::chrono::steady_clock::time_point last_step_steady_;
  std::chrono::steady_clock::time_point last_diag_steady_;
  std::chrono::steady_clock::time_point last_cmd_steady_;
  std::chrono::steady_clock::time_point last_backend_cmd_steady_;
  std::chrono::steady_clock::time_point last_safety_steady_;
  std::chrono::steady_clock::time_point last_odom_steady_;

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr diag_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr backend_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr fallback_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<go2_interfaces::msg::SafetyStatus>::SharedPtr safety_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace go2_simulation

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<go2_simulation::SimMotionAdapterNode>());
  rclcpp::shutdown();
  return 0;
}
