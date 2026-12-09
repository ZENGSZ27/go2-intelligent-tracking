#include <algorithm>
#include <cstdint>
#include <cstring>
#include <deque>
#include <optional>
#include <chrono>
#include "go2_navigation/barrier_cloud_witness.hpp"
#include "go2_navigation/bypass_prior_guard.hpp"
#include "go2_navigation/sealed_corridor.hpp"
#include "tf2/LinearMath/Transform.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include <cmath>
#include <iomanip>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "go2_interfaces/msg/behavior_state.hpp"
#include "go2_interfaces/msg/target_state.hpp"
#include "go2_navigation/dwa_planner.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "std_msgs/msg/string.hpp"

namespace go2_navigation {

namespace {

double quatToYaw(const geometry_msgs::msg::Quaternion& q) {
  const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
  const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  return std::atan2(siny_cosp, cosy_cosp);
}

// Lightweight JSON array parser for /fusion/obstacle_clusters {"frame_id":...,"obstacles":[{...}]}
std::vector<DynamicObstacle2D> parseObstacleClustersJson(
    const std::string& json,
    bool has_odom,
    double odom_x,
    double odom_y,
    double odom_yaw) {
  std::vector<DynamicObstacle2D> out;
  bool in_odom = (json.find("\"frame_id\":\"odom\"") != std::string::npos);
  const size_t arr_pos = json.find("\"obstacles\":[");
  if (arr_pos == std::string::npos) return out;

  auto extractDouble = [](const std::string& obj, const std::string& key, double def_val) {
    const size_t kpos = obj.find("\"" + key + "\":");
    if (kpos == std::string::npos) return def_val;
    const size_t vstart = kpos + key.size() + 3;
    try {
      return std::stod(obj.substr(vstart));
    } catch (...) {
      return def_val;
    }
  };

  size_t pos = arr_pos + 12;
  const double c = std::cos(odom_yaw);
  const double s = std::sin(odom_yaw);

  while (pos < json.size()) {
    const size_t obj_start = json.find('{', pos);
    if (obj_start == std::string::npos) break;
    const size_t obj_end = json.find('}', obj_start);
    if (obj_end == std::string::npos) break;
    const std::string obj = json.substr(obj_start, obj_end - obj_start + 1);
    pos = obj_end + 1;

    const bool is_moving = (obj.find("\"is_moving\":true") != std::string::npos);
    if (!is_moving) continue;

    double ox = extractDouble(obj, "x", 0.0);
    double oy = extractDouble(obj, "y", 0.0);
    double vx = extractDouble(obj, "vx", 0.0);
    double vy = extractDouble(obj, "vy", 0.0);
    const double rad = extractDouble(obj, "radius", 0.25);

    DynamicObstacle2D dyn;
    if (in_odom) {
      if (!has_odom) continue;
      const double dx = ox - odom_x;
      const double dy = oy - odom_y;
      dyn.x = dx * c + dy * s;
      dyn.y = -dx * s + dy * c;
      dyn.vx = vx * c + vy * s;
      dyn.vy = -vx * s + vy * c;
    } else {
      dyn.x = ox;
      dyn.y = oy;
      dyn.vx = vx;
      dyn.vy = vy;
    }
    dyn.radius = rad;
    dyn.is_moving = true;
    out.push_back(dyn);
  }
  return out;
}

}  // namespace

class LocalPlannerNode : public rclcpp::Node {
 public:
  LocalPlannerNode() : Node("local_planner_node") {
    tracking_cmd_topic_ =
        declare_parameter<std::string>("tracking_cmd_topic", "/tracking/cmd_vel");
    planning_cmd_topic_ =
        declare_parameter<std::string>("planning_cmd_topic", "/planning/cmd_vel");
    nav2_cmd_topic_ =
        declare_parameter<std::string>("nav2_cmd_topic", "/nav2/cmd_vel");
    scan_topic_ = declare_parameter<std::string>("scan_topic", "/scan");
    odom_topic_ = declare_parameter<std::string>("odom_topic", "/odom");
    target_topic_ = declare_parameter<std::string>("target_topic", "/perception/target");
    behavior_topic_ = declare_parameter<std::string>("behavior_topic", "/behavior/state");
    obstacle_points_topic_ =
        declare_parameter<std::string>("obstacle_points_topic", "/fusion/obstacle_points");
    obstacle_clusters_topic_ =
        declare_parameter<std::string>("obstacle_clusters_topic", "/fusion/obstacle_clusters");
    local_plan_topic_ =
        declare_parameter<std::string>("local_plan_topic", "/navigation/local_plan");
    status_topic_ =
        declare_parameter<std::string>("status_topic", "/navigation/status");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_footprint");

    const std::string mode_str = declare_parameter<std::string>("planner_mode", "v2_dwa");
    planner_mode_ = parsePlannerMode(mode_str);
    control_rate_hz_ = declare_parameter<double>("control_rate_hz", 20.0);
    cmd_timeout_sec_ = declare_parameter<double>("cmd_timeout_sec", 0.50);
    scan_timeout_sec_ = declare_parameter<double>("scan_timeout_sec", 0.60);
    cloud_timeout_sec_ = declare_parameter<double>("cloud_timeout_sec", 0.60);
    clusters_timeout_sec_ = declare_parameter<double>("clusters_timeout_sec", 0.60);
    nav2_timeout_sec_ = declare_parameter<double>("nav2_timeout_sec", 0.50);
    require_behavior_active_ = declare_parameter<bool>("require_behavior_active", false);

    cfg_.vx_min = declare_parameter<double>("vx_min", -0.25);
    cfg_.vx_max = declare_parameter<double>("vx_max", 0.42);
    cfg_.vy_max = declare_parameter<double>("vy_max", 0.20);
    cfg_.wz_max = declare_parameter<double>("wz_max", 0.75);
    cfg_.max_accel_vx = declare_parameter<double>("max_accel_vx", 1.10);
    cfg_.max_accel_vy = declare_parameter<double>("max_accel_vy", 0.80);
    cfg_.max_accel_wz = declare_parameter<double>("max_accel_wz", 1.80);

    cfg_.scan_noise_floor_m = declare_parameter<double>("scan_noise_floor_m", 0.14);
    cfg_.stop_distance_m = declare_parameter<double>("stop_distance_m", 0.50);
    cfg_.slowdown_distance_m = declare_parameter<double>("slowdown_distance_m", 1.10);
    cfg_.omni_stop_distance_m = declare_parameter<double>("omni_stop_distance_m", 0.30);
    cfg_.min_slowdown_scale = declare_parameter<double>("min_slowdown_scale", 0.25);

    cfg_.sim_time_sec = declare_parameter<double>("sim_time_sec", 1.80);
    cfg_.sim_dt_sec = declare_parameter<double>("sim_dt_sec", 0.20);
    cfg_.window_dt_sec = declare_parameter<double>("window_dt_sec", 0.35);
    cfg_.vx_samples = declare_parameter<int>("vx_samples", 7);
    cfg_.vy_samples = declare_parameter<int>("vy_samples", 5);
    cfg_.wz_samples = declare_parameter<int>("wz_samples", 9);
    cfg_.max_obstacle_range_m = declare_parameter<double>("max_obstacle_range_m", 3.80);
    cfg_.obstacle_grid_res_m = declare_parameter<double>("obstacle_grid_res_m", 0.06);
    cfg_.robot_front_circle_x = declare_parameter<double>("robot_front_circle_x", 0.16);
    cfg_.robot_rear_circle_x = declare_parameter<double>("robot_rear_circle_x", -0.16);
    cfg_.robot_circle_radius = declare_parameter<double>("robot_circle_radius", 0.30);
    cfg_.strict_v2_safety = declare_parameter<bool>(
                                "strict_v2_safety", planner_mode_ == PlannerMode::V2_DWA) &&
                            planner_mode_ == PlannerMode::V2_DWA;
    cfg_.hard_clearance_m = std::max(0.0, declare_parameter<double>("hard_clearance_m", 0.15));
    cfg_.dynamic_safety_margin_m = declare_parameter<double>("dynamic_safety_margin_m", 0.23);
    cfg_.soft_clearance_m = declare_parameter<double>("soft_clearance_m", 0.34);
    cfg_.clearance_cap_m = declare_parameter<double>("clearance_cap_m", 0.85);
    cfg_.target_personal_space_m = declare_parameter<double>("target_personal_space_m", 0.42);

    cfg_.w_cmd_vel = declare_parameter<double>("w_cmd_vel", 1.4);
    cfg_.w_goal_progress = declare_parameter<double>("w_goal_progress", 5.0);
    cfg_.w_clearance = declare_parameter<double>("w_clearance", 2.5);
    cfg_.w_soft_clearance = declare_parameter<double>("w_soft_clearance", 3.0);
    cfg_.w_heading = declare_parameter<double>("w_heading", 0.75);
    cfg_.w_smooth = declare_parameter<double>("w_smooth", 0.35);
    cfg_.w_stagnation = declare_parameter<double>("w_stagnation", 2.0);
    cfg_.w_hysteresis = declare_parameter<double>("w_hysteresis", 2.2);

    const bool barrier_requested = declare_parameter<bool>("strict_v2_barrier_hold_enabled", false);
    if (barrier_requested && cfg_.strict_v2_safety && planner_mode_ == PlannerMode::V2_DWA) {
      RCLCPP_INFO(get_logger(),"Strict V2 barrier witness ENABLED: raw=/lidar/points base=%s",base_frame_.c_str());
      barrier_tf_ = std::make_unique<tf2_ros::Buffer>(get_clock());
      barrier_listener_ = std::make_unique<tf2_ros::TransformListener>(*barrier_tf_);
      raw_lidar_ = create_subscription<sensor_msgs::msg::PointCloud2>(
          "/lidar/points", rclcpp::SensorDataQoS().keep_last(1),
          [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr m) {
            raw_head_ns_=rclcpp::Time(m->header.stamp).nanoseconds();
            if (!barrier_hold_) return;
            const int64_t ns=rclcpp::Time(m->header.stamp).nanoseconds();
            if (ns<=std::max(hold_stamp_,last_cloud_stamp_) ||
                (!cloud_queue_.empty() && ns<=cloud_queue_.back().ns)) return;
            cloud_queue_.push_back({m,ns,monoSec()});
            if (cloud_queue_.size()>12) { ++bc_.overflow; cloud_queue_.pop_front();barrier_witness_.noteMissing(); }
          });
    }
    planner_.setConfig(cfg_);

    auto reliable_qos = rclcpp::QoS(10).reliable().durability_volatile();
    auto reliable_cmd = rclcpp::QoS(5).reliable().durability_volatile();

    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>(planning_cmd_topic_, reliable_cmd);
    plan_pub_ = create_publisher<nav_msgs::msg::Path>(local_plan_topic_, reliable_qos);
    status_pub_ = create_publisher<std_msgs::msg::String>(status_topic_, reliable_qos);

    tracking_sub_ = create_subscription<geometry_msgs::msg::Twist>(
        tracking_cmd_topic_, reliable_cmd,
        std::bind(&LocalPlannerNode::trackingCmdCallback, this, std::placeholders::_1));
    nav2_sub_ = create_subscription<geometry_msgs::msg::Twist>(
        nav2_cmd_topic_, reliable_cmd,
        std::bind(&LocalPlannerNode::nav2CmdCallback, this, std::placeholders::_1));
    // Near an obstacle DWA evaluation can take longer than one acquisition.
    // In the opt-in experiment skip superseded DDS samples before callback,
    // retaining only causal application-side history for exact TF admission.
    auto scan_qos = rclcpp::SensorDataQoS();
    auto odom_qos = reliable_qos;
    if (barrier_tf_) { scan_qos.keep_last(1); odom_qos.keep_last(1); }
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
        scan_topic_, scan_qos,
        std::bind(&LocalPlannerNode::scanCallback, this, std::placeholders::_1));
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        odom_topic_, odom_qos,
        std::bind(&LocalPlannerNode::odomCallback, this, std::placeholders::_1));
    target_sub_ = create_subscription<go2_interfaces::msg::TargetState>(
        target_topic_, reliable_cmd,
        std::bind(&LocalPlannerNode::targetCallback, this, std::placeholders::_1));
    behavior_sub_ = create_subscription<go2_interfaces::msg::BehaviorState>(
        behavior_topic_, reliable_qos,
        std::bind(&LocalPlannerNode::behaviorCallback, this, std::placeholders::_1));
    obs_pts_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        obstacle_points_topic_, rclcpp::SensorDataQoS(),
        std::bind(&LocalPlannerNode::obstaclePointsCallback, this, std::placeholders::_1));
    clusters_sub_ = create_subscription<std_msgs::msg::String>(
        obstacle_clusters_topic_, reliable_qos,
        std::bind(&LocalPlannerNode::clustersCallback, this, std::placeholders::_1));

    const auto period = std::chrono::duration<double>(1.0 / std::max(1.0, control_rate_hz_));
    timer_ = create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(period),
        std::bind(&LocalPlannerNode::controlLoop, this));

    RCLCPP_INFO(
        get_logger(),
        "local_planner_node started: mode=%s, %s -> %s (%.1f Hz)",
        plannerModeName(planner_mode_).c_str(),
        tracking_cmd_topic_.c_str(), planning_cmd_topic_.c_str(), control_rate_hz_);
  }

 private:
  static double monoSec() {
    return std::chrono::duration<double>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
  }

  void trackingCmdCallback(const geometry_msgs::msg::Twist::ConstSharedPtr msg) {
    desired_cmd_.vx = msg->linear.x;
    desired_cmd_.vy = msg->linear.y;
    desired_cmd_.wz = msg->angular.z;
    last_cmd_mono_ = monoSec();
    has_cmd_ = true;
    // V1 is a guarded command filter, not a trajectory search. Re-evaluate its
    // complete scan/behavior/freshness gates on new input as well as heartbeat.
    if (planner_mode_ == PlannerMode::V1_SAFETY_ZONE) {
      controlLoop();
    }
  }

  void nav2CmdCallback(const geometry_msgs::msg::Twist::ConstSharedPtr msg) {
    nav2_cmd_.vx = msg->linear.x;
    nav2_cmd_.vy = msg->linear.y;
    nav2_cmd_.wz = msg->angular.z;
    last_nav2_mono_ = monoSec();
    has_nav2_cmd_ = true;
  }

  void scanCallback(const sensor_msgs::msg::LaserScan::ConstSharedPtr msg) {
    if (barrier_tf_) {
      const int64_t ns=rclcpp::Time(msg->header.stamp).nanoseconds();
      if (ns>0 && (scan_queue_.empty() || ns>scan_queue_.back().ns)) {
        scan_queue_.push_back({msg,ns,monoSec()});
        if (scan_queue_.size()>16) scan_queue_.pop_front();
      }
    }
    latest_scan_ = *msg;
    last_scan_mono_ = monoSec();
    has_scan_ = true;
  }

  void odomCallback(const nav_msgs::msg::Odometry::ConstSharedPtr msg) {
    odom_x_ = msg->pose.pose.position.x;
    odom_y_ = msg->pose.pose.position.y;
    odom_yaw_ = quatToYaw(msg->pose.pose.orientation);
    odom_vel_.vx = msg->twist.twist.linear.x;
    odom_vel_.vy = msg->twist.twist.linear.y;
    odom_vel_.wz = msg->twist.twist.angular.z;
    if (barrier_tf_) {
      barrier_odom_frame_=msg->header.frame_id+"/"+msg->child_frame_id;
      ++bd_.odom;
    }
    if (barrier_tf_ && msg->header.frame_id=="odom" && msg->child_frame_id==base_frame_) {
      odom_stamp_=rclcpp::Time(msg->header.stamp).nanoseconds();
      // Buffer acquisition data, do not grant a future stamp permission. A ROS
      // /clock callback can arrive after its odom callback in this executor.
      if (odom_stamp_>0 && std::isfinite(odom_x_) && std::isfinite(odom_y_) &&
          std::isfinite(odom_yaw_) && (poses_.empty() || odom_stamp_>poses_.back().stamp)) {
        poses_.push_back({odom_stamp_,odom_x_,odom_y_,odom_yaw_,odom_vel_});
        while (poses_.size()>128 || poses_.back().stamp-poses_.front().stamp>1000000000)
          poses_.pop_front();
      }
    } else if (barrier_tf_) { odom_stamp_=0; poses_.clear(); travel_stamp_=0; }
    last_odom_mono_ = monoSec();
    has_odom_ = true;
  }

  // Exact acquisition time only. Zero stamps request TF's latest value and must be rejected.
  std::optional<tf2::Transform> toOdom(const std::string& frame, const rclcpp::Time& t) {
    if (frame.empty() || t.nanoseconds() <= 0) return {};
    try {
      const auto tr = barrier_tf_->lookupTransform("odom", frame, t).transform;
      const auto& q = tr.rotation;
      const auto& v = tr.translation;
      tf2::Quaternion rot(q.x,q.y,q.z,q.w);
      if (!std::isfinite(rot.length2()) || std::abs(rot.length2()-1.) > .001 ||
          !std::isfinite(v.x) || !std::isfinite(v.y) || !std::isfinite(v.z)) return {};
      return tf2::Transform(rot, tf2::Vector3(v.x,v.y,v.z));
    } catch (const tf2::TransformException&) { return {}; }
  }

  bool freshStamp(int64_t stamp) const {
    const auto n = now().nanoseconds();
    return stamp > 0 && stamp <= n && n-stamp <= 250000000;
  }

  // Fit a front-plane normal to central returns near measured forward travel. Never
  // use the world axes, robot search rotation, target location, or evaluator truth.
  std::optional<BarrierPlaneSeed> closedSeed(const tf2::Transform& scan_tf, const sensor_msgs::msg::LaserScan& scan) {
    const auto fwd = scan_tf.getBasis()*tf2::Vector3(1,0,0);
    const auto up = scan_tf.getBasis()*tf2::Vector3(0,0,1);
    trace_scan_yaw_=std::atan2(fwd.y(),fwd.x());
    if (up.z() < .999) { trace_stage_="tilt"; ++bd_.tilt; return {}; }
    const double scan_yaw = std::atan2(fwd.y(),fwd.x());
    const double expected = travel_yaw_ - scan_yaw;
    constexpr double pi = 3.141592653589793;
    std::vector<std::pair<double,double>> plane;
    double mx=0,my=0;
    for (size_t i=0;i<scan.ranges.size();++i) {
      const double a=scan.angle_min+i*double(scan.angle_increment), r=scan.ranges[i];
      if (std::abs(std::remainder(a-expected,2*pi)) > .16 || !std::isfinite(r) ||
          r<=scan.range_min || r>=scan.range_max) continue;
      plane.emplace_back(r*std::cos(a),r*std::sin(a));
      mx+=plane.back().first; my+=plane.back().second;
    }
    if (plane.size()<5) { trace_stage_="few_central"; ++bd_.few; return {}; }
    mx/=plane.size(); my/=plane.size();
    double xx=0,xy=0,yy=0;
    for (const auto& pt:plane) {
      const double x=pt.first-mx,y=pt.second-my; xx+=x*x;xy+=x*y;yy+=y*y;
    }
    if (xx+yy<.001) { trace_stage_="degenerate"; ++bd_.flat; return {}; }
    double heading=.5*std::atan2(2*xy,xx-yy)+pi/2;
    if (std::cos(heading-expected)<0) heading+=pi;
    trace_fit_=scan_yaw+heading;
    trace_depth_=mx*std::cos(heading)+my*std::sin(heading);
    if (std::abs(std::remainder(heading-expected,2*pi))>.36) { trace_stage_="heading_offset"; ++bd_.heading; return {}; }
    if (!scanProvesSealedCorridor(scan.ranges,scan.angle_min,scan.angle_increment,
            scan.range_min,scan.range_max,heading)) { trace_stage_="contour"; ++bd_.geometry; return {}; }
    std::vector<double> depths;
    for (size_t i=0;i<scan.ranges.size();++i) {
      const double a=scan.angle_min+i*double(scan.angle_increment)-heading;
      if (std::abs(std::remainder(a,2*pi))<=.105) depths.push_back(scan.ranges[i]*std::cos(a));
    }
    if (depths.empty()) return {};
    auto m=depths.begin()+depths.size()/2; std::nth_element(depths.begin(),m,depths.end());
    const auto center=scan_tf*tf2::Vector3(*m*std::cos(heading),*m*std::sin(heading),0);
    trace_depth_=*m; trace_stage_="proof";
    return BarrierPlaneSeed{center.x(),center.y(),scan_yaw+heading};
  }

  // The raw sensor emits little-endian FLOAT32 XYZ in simulation. Respect row padding;
  // unknown layouts, invalid transforms, stale samples and absent rays cannot prove open.
  void considerCloud() {
    // Preserve not-yet-admissible clouds rather than replacing them on receipt.
    // Consume in acquisition order: an expired/dropout breaks consecutive evidence.
    const int64_t clock_ns=now().nanoseconds(); const double receipt=monoSec();
    while (!cloud_queue_.empty()) {
      const auto& q=cloud_queue_.front();
      if (q.ns>std::max(hold_stamp_,last_cloud_stamp_) &&
          clock_ns-q.ns<=250000000 && receipt-q.received<=.25) break;
      ++bc_.expired; cloud_queue_.pop_front(); barrier_witness_.noteMissing();
    }
    if(cloud_queue_.empty()) { ++bc_.empty; return; }
    if(cloud_queue_.front().ns>clock_ns) { ++bc_.future; return; }
    const auto cloud=cloud_queue_.front().msg;
    const rclcpp::Time t(cloud->header.stamp,get_clock()->get_clock_type());
    const auto sensor=toOdom(cloud->header.frame_id,t), robot=toOdom(base_frame_,t);
    if (!sensor || !robot) { ++bc_.tf; return; }  // Retry exact TF until the sample expires.
    last_cloud_stamp_=t.nanoseconds(); cloud_queue_.pop_front();
    const auto missing = [this]() { barrier_witness_.noteMissing(); };
    auto at=poses_.rbegin(); while(at!=poses_.rend() && at->stamp>t.nanoseconds()) ++at;
    if (at==poses_.rend() || !has_odom_ || receipt-last_odom_mono_>.25 ||
        !freshStamp(at->stamp) || t.nanoseconds()-at->stamp>250000000) {
      ++bc_.odom_time; return missing();
    }
    if (std::hypot(at->v.vx,at->v.vy)>.025 || std::abs(at->v.wz)>.05 ||
        !std::isfinite(at->v.vx) || !std::isfinite(at->v.vy) || !std::isfinite(at->v.wz)) {
      ++bc_.motion; return missing();
    }
    if (!barrier_witness_.armed() && (last_closed_scan_<=0 ||
        std::abs(t.nanoseconds()-last_closed_scan_)>200000000)) {
      ++bc_.closed_scan; return missing();
    }
    const auto bad_layout=[this,&missing]() { ++bc_.layout; missing(); };
    if (!cloud->width || !cloud->height || cloud->is_bigendian || !cloud->point_step ||
        uint64_t(cloud->width)*cloud->height>100000 ||
        uint64_t(cloud->width)*cloud->point_step>cloud->row_step ||
        uint64_t(cloud->height)*cloud->row_step>cloud->data.size()) return bad_layout();
    uint32_t offsets[3]{};
    for (int k=0;k<3;++k) {
      const std::string key(1,"xyz"[k]); bool found=false;
      for (const auto& f:cloud->fields) if (f.name==key) {
        if (found || f.datatype!=sensor_msgs::msg::PointField::FLOAT32 || f.count!=1 ||
            uint64_t(f.offset)+sizeof(float)>cloud->point_step) return bad_layout();
        offsets[k]=f.offset;found=true;
      }
      if (!found) return bad_layout();
    }
    BarrierCloudFrame frame{};
    frame.stamp_ns=t.nanoseconds(); frame.now_ns=now().nanoseconds();
    const auto b=robot->getOrigin(); const auto o=sensor->getOrigin();
    // Use the frozen odom-frame ground datum, not sensor height or a per-frame rebasing.
    if (!ground_z_) ground_z_=b.z();
    frame.sensor={o.x(),o.y(),o.z()-*ground_z_}; frame.robot_x=b.x();frame.robot_y=b.y();
    const auto f=robot->getBasis()*tf2::Vector3(1,0,0);
    frame.robot_yaw=std::atan2(f.y(),f.x());
    for (uint32_t r=0;r<cloud->height;++r) for (uint32_t c=0;c<cloud->width;++c) {
      const auto* d=cloud->data.data()+size_t(r)*cloud->row_step+size_t(c)*cloud->point_step;
      float v[3];for(int k=0;k<3;++k) std::memcpy(v+k,d+offsets[k],sizeof(float));
      if (!std::isfinite(v[0])||!std::isfinite(v[1])||!std::isfinite(v[2])) continue;
      const auto p=(*sensor)*tf2::Vector3(v[0],v[1],v[2]);
      frame.points.push_back({p.x(),p.y(),p.z()-*ground_z_});
    }
    ++bc_.parsed;bc_.points=frame.points.size();
    if (!barrier_witness_.armed()) {
      ++bc_.enroll; barrier_witness_.observeClosed(frame,hold_seed_);
    } else if (++bc_.open, barrier_witness_.observeOpen(frame)) {
      ++bc_.released;
      cloud_queue_.clear(); barrier_hold_=false; closure_count_=0;barrier_witness_.reset();ground_z_.reset();
      travel_stamp_=0; last_closed_scan_=0;
      RCLCPP_INFO(get_logger(),"Spatial barrier hold released by fresh raw lidar; normal gates still apply");
    }
  }

  // Only an orientation prior for the independent fit; never evidence that a barrier
  // exists or is clear. Admit actual stamped odometry no later than this scan.
  bool recentApproach(int64_t scan_stamp) {
    if (poses_.empty() || !freshStamp(scan_stamp) || monoSec()-last_odom_mono_>.25) {
      trace_stage_="odom_missing_or_stale"; return false;
    }
    auto cur=poses_.rbegin();
    while (cur!=poses_.rend() && cur->stamp>scan_stamp) ++cur;
    if (cur==poses_.rend()) { trace_stage_="no_odom_before_scan"; return false; }
    trace_pose_stamp_=cur->stamp;trace_px_=cur->x;trace_py_=cur->y;trace_yaw_=cur->yaw;
    // This sample seeds the scan's fit direction only, not the current command
    // or any release decision. Its independent comparison is to the already
    // age-checked acquisition, not to processing time a second time.
    if (scan_stamp-cur->stamp>250000000) {
      trace_stage_="odom_too_old"; return false;
    }
    trace_stage_="no_recent_translation";
    if (cur->stamp>prior_checked_stamp_ && prior_guard_.allows(cur->stamp)) {
      prior_checked_stamp_=cur->stamp;
      const double vx=cur->v.vx,vy=cur->v.vy,wz=cur->v.wz;
      bool valid_twist=vx>.06 && std::abs(vy)<.4*vx && std::abs(wz)<.5 && std::isfinite(vx);
      double axis=cur->yaw+std::atan2(vy,vx);
      bool valid_displacement=false;
      if (!valid_twist) {
        auto old=cur; ++old;
        for (;old!=poses_.rend();++old) {
          const int64_t dt=cur->stamp-old->stamp;
          if(dt<350000000) continue;
          if(dt>550000000 || !prior_guard_.allows(old->stamp)) break;
          const double dx=cur->x-old->x,dy=cur->y-old->y;
          const double dist=std::hypot(dx,dy), sec=dt*1e-9;
          if (dist<.035 || dist/sec>.85 ||
              std::abs(std::remainder(cur->yaw-old->yaw,6.283185307179586))>.5*sec) break;
          const double longitudinal=dx*std::cos(cur->yaw)+dy*std::sin(cur->yaw);
          const double lateral=-dx*std::sin(cur->yaw)+dy*std::cos(cur->yaw);
          if (longitudinal>.06*sec && std::abs(lateral)<.4*longitudinal) {
            axis=std::atan2(dy,dx); valid_displacement=true;
          }
          break;
        }
      }
      if (valid_twist || valid_displacement) {
        ++bd_.travel;
        if(valid_displacement) ++bd_.displacement;
        travel_yaw_=axis; travel_stamp_=cur->stamp; prior_x_=cur->x;prior_y_=cur->y;
      }
    }
    if (travel_stamp_<=0 || scan_stamp<travel_stamp_ ||
        scan_stamp-travel_stamp_>=5000000000LL) return false;
    const auto base=toOdom(base_frame_,rclcpp::Time(scan_stamp,get_clock()->get_clock_type()));
    if (!base) { trace_stage_="prior_exact_base_tf_pending"; return false; }
    const auto p=base->getOrigin();
    return std::hypot(p.x()-prior_x_,p.y()-prior_y_)<.50;
  }

  bool barrierBlocksMotion() {
    if (!barrier_tf_) return false;
    const int64_t clock_ns=now().nanoseconds(); const double receipt=monoSec();
    const sensor_msgs::msg::LaserScan* scan=&latest_scan_;
    double received=last_scan_mono_; bool timely=false;
    for (auto it=scan_queue_.rbegin();it!=scan_queue_.rend();++it) {
      if (it->ns>clock_ns) continue; // A later timer may admit the still-buffered frame.
      if (clock_ns-it->ns>250000000 || receipt-it->received>.25) break;
      scan=it->msg.get(); received=it->received; timely=true; break;
    }
    const rclcpp::Time t(scan->header.stamp,get_clock()->get_clock_type());
    const auto n=t.nanoseconds();
    trace_fit_=trace_depth_=trace_scan_yaw_=trace_px_=trace_py_=trace_yaw_=
        std::numeric_limits<double>::quiet_NaN();
    trace_pose_stamp_=0;
    trace_stage_=!has_scan_ ? "missing_scan" : (receipt-received>.25 ? "stale_receipt" :
        (n>clock_ns ? "future_scan" : (clock_ns-n>250000000 ? "old_ros_scan" : "duplicate_scan")));
    ++bd_.calls;
    if (n!=bd_.prev) { ++bd_.scans; bd_.prev=n; }
    if (!timely) ++bd_.stale;
    const bool candidate_tick=timely && n>last_witness_scan_;
    const bool prior=candidate_tick && (barrier_hold_ || recentApproach(n));
    if (candidate_tick && !prior) ++bd_.no_travel;
    if (prior) {
      const auto transform=toOdom(scan->header.frame_id,t);
      if (!transform) { ++bd_.tf_fail; trace_stage_="exact_tf_pending"; }
      if (transform) {
        ++bd_.tf_ok;
        last_witness_scan_=n;
        const auto seed=closedSeed(*transform,*scan);
        if (seed) {
          ++bd_.proof; trace_stage_="positive_single";
          const bool same_plane=last_closed_scan_>0 &&
              std::hypot(seed->x-hold_seed_.x,seed->y-hold_seed_.y)<.10 &&
              std::cos(seed->heading-hold_seed_.heading)>.995;
          if (!barrier_hold_) {
            // One complete wall-to-wall measurement is sufficient to BRAKE, not
            // to arm or release. Freeze the initial measured plane; never replace
            // it with a later surface or clear it on timeout/lost observations.
            barrier_hold_=true; hold_seed_=*seed; hold_stamp_=n; last_closed_scan_=n;
            closure_count_=1; ground_z_.reset(); trace_stage_="provisional_brake";
            RCLCPP_INFO(get_logger(),"Provisional brake on fresh wall-to-wall return; awaiting independent closed lidar enrollment");
          } else if (same_plane) {
            if (n-last_closed_scan_<250000000) {
              ++bd_.consistent; closure_count_=2; trace_stage_="positive_pair";
            }
            last_closed_scan_=n;
          }
        } else if (!barrier_hold_) { closure_count_=0; last_closed_scan_=0; }
      }
    }
    // Defer output in small batches to the existing diagnostics heartbeat, not a
    // log call from each scan callback. Values absent at the decision stay NaN.
    const bool fit_band=trace_depth_>=.55 && trace_depth_<=1.65;
    auto& last_trace=timely ? trace_last_ns_ : trace_last_reject_ns_;
    const bool trace_due=n>last_trace &&
        (n-last_trace >= (fit_band ? 140000000LL : 650000000LL));
    if (has_scan_ && (candidate_tick || !timely) && trace_due && trace_records_<220 &&
        trace_pending_<14) {
      last_trace=n;++trace_records_;++trace_pending_;
      traces_ << std::setprecision(6) << "\n barrier_sample ns="<<n<<" now_ns="<<clock_ns<<" receipt_age="<<receipt-received<<" frame="<<scan->header.frame_id
              <<" pose_ns="<<trace_pose_stamp_<<" pose="<<trace_px_<<","<<trace_py_<<","<<trace_yaw_
              <<" prior_ns="<<travel_stamp_<<" prior_world="<<travel_yaw_
              <<" scan_yaw="<<trace_scan_yaw_<<" fit_world="<<trace_fit_<<" front_m="<<trace_depth_
              <<" stage="<<trace_stage_;
    }
    if (barrier_hold_) considerCloud();
    return barrier_hold_;
  }

  void targetCallback(const go2_interfaces::msg::TargetState::ConstSharedPtr msg) {
    target_.has_target = (msg->tracking_status != go2_interfaces::msg::TargetState::STATUS_LOST &&
                          msg->tracking_status != go2_interfaces::msg::TargetState::STATUS_NONE);
    target_.distance_valid = msg->distance_valid;
    target_.x = msg->position_3d.x;
    target_.y = msg->position_3d.y;
    target_.bearing = msg->bearing;
    last_target_mono_ = monoSec();
  }

  void behaviorCallback(const go2_interfaces::msg::BehaviorState::ConstSharedPtr msg) {
    behavior_state_ = msg->state;
    has_behavior_ = true;
  }

  void obstaclePointsCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
    std::vector<ObstaclePoint2D> pts;
    pts.reserve(static_cast<size_t>(msg->width) * msg->height);
    try {
      sensor_msgs::PointCloud2ConstIterator<float> ix(*msg, "x");
      sensor_msgs::PointCloud2ConstIterator<float> iy(*msg, "y");
      sensor_msgs::PointCloud2ConstIterator<float> iz(*msg, "z");
      for (; ix != ix.end(); ++ix, ++iy, ++iz) {
        if (!std::isfinite(*ix) || !std::isfinite(*iy) || !std::isfinite(*iz)) continue;
        if (*iz < 0.06f || *iz > 1.10f) continue;
        pts.push_back(ObstaclePoint2D{static_cast<double>(*ix), static_cast<double>(*iy)});
      }
      cloud_obs_pts_ = std::move(pts);
      last_cloud_mono_ = monoSec();
      has_cloud_obs_ = true;
    } catch (const std::exception&) {
    }
  }

  void clustersCallback(const std_msgs::msg::String::ConstSharedPtr msg) {
    latest_clusters_json_ = msg->data;
    last_clusters_mono_ = monoSec();
    has_clusters_ = true;
  }

  void controlLoop() {
    const double now_m = monoSec();
    if (barrier_tf_ && now_m>=next_diag_mono_) {
      next_diag_mono_=now_m+5.;
      std::ostringstream d;
      const int64_t report_now=now().nanoseconds();
      const auto head_age=[report_now](int64_t ns) {
        return ns>0 ? (report_now-ns)*1e-6 : std::numeric_limits<double>::quiet_NaN();
      };
      d<<"strict V2 barrier diag: scan_frame="<<latest_scan_.header.frame_id
       <<" scan_head_age_ms="<<head_age(rclcpp::Time(latest_scan_.header.stamp).nanoseconds())
       <<" raw_head_age_ms="<<head_age(raw_head_ns_)<<" odom_head_age_ms="<<head_age(odom_stamp_)
       <<" odom_frames="<<barrier_odom_frame_<<" odom_updates="<<bd_.odom
       <<" displacement_priors="<<bd_.displacement<<" travel_updates="<<bd_.travel<<" gated_loop_calls="<<bd_.calls
       <<" distinct_scans="<<bd_.scans<<" stale_ticks="<<bd_.stale
       <<" no_travel_ticks="<<bd_.no_travel<<" tf_retry_ticks="<<bd_.tf_fail
       <<" tf_ok_scans="<<bd_.tf_ok<<" fit_tilt="<<bd_.tilt<<" fit_few="<<bd_.few
       <<" fit_degenerate="<<bd_.flat<<" fit_heading="<<bd_.heading
       <<" geometry_rejected="<<bd_.geometry<<" proofs="<<bd_.proof
       <<" consistent_pairs="<<bd_.consistent<<" hold="<<barrier_hold_
       <<" armed="<<barrier_witness_.armed();
      const auto& ws=barrier_witness_.stats();
      d<<" cloud_empty_ticks="<<bc_.empty<<" future_ticks="<<bc_.future<<" tf_ticks="<<bc_.tf
       <<" expired_clouds="<<bc_.expired<<" overflow="<<bc_.overflow<<" odom_time="<<bc_.odom_time
       <<" not_stationary="<<bc_.motion<<" no_closed_scan="<<bc_.closed_scan<<" invalid_layout="<<bc_.layout
       <<" parsed_frames="<<bc_.parsed<<" last_points="<<bc_.points<<" enroll_calls="<<bc_.enroll
       <<" open_calls_total="<<bc_.open<<" releases="<<bc_.released<<" inactive_hold_ticks="<<bc_.behavior
       <<" cmd_timeout_hold_ticks="<<bc_.cmd<<" helper_open_calls="<<ws.open_calls
       <<" helper_bad_frame="<<ws.bad_frame<<" bad_stamp="<<ws.bad_stamp<<" pose_changed="<<ws.pose_changed
       <<" near_veto="<<ws.near_veto<<" no_match="<<ws.no_match<<" gaps="<<ws.gaps
       <<" clear_frames="<<ws.clear_frames<<" missing="<<ws.missing<<" clear_run="<<ws.clear_run
       <<" anchors="<<ws.anchors<<" far_hits="<<ws.far_hits<<" first_unmatched_yz="
       <<ws.unmatched_y<<","<<ws.unmatched_z;
      d<<traces_.str();
      traces_.str(""); traces_.clear(); trace_pending_=0;
      RCLCPP_INFO(get_logger(),"%s",d.str().c_str());
    }

    // Check behavior state gating
    bool behavior_allows = true;
    if (has_behavior_) {
      const uint8_t s = behavior_state_;
      behavior_allows =
          (s == go2_interfaces::msg::BehaviorState::STATE_TRACKING ||
           s == go2_interfaces::msg::BehaviorState::STATE_OCCLUDED_PREDICT ||
           s == go2_interfaces::msg::BehaviorState::STATE_SEARCHING);
    } else if (require_behavior_active_) {
      behavior_allows = false;
    }

    if (!behavior_allows) {
      if(barrier_hold_) ++bc_.behavior;
      planner_.resetState();
      publishZeroAndStatus("behavior_inactive", std::numeric_limits<double>::infinity(), false);
      return;
    }

    // Gather fresh scan & obstacle points
    ScanSectorMetrics scan_metrics;
    std::vector<float> scan_ranges;
    double angle_min = -3.14159265358979323846;
    double angle_inc = 0.0;
    double range_min = 0.15;
    double range_max = 15.0;
    if (has_scan_ && (now_m - last_scan_mono_) <= scan_timeout_sec_) {
      scan_ranges = latest_scan_.ranges;
      angle_min = latest_scan_.angle_min;
      angle_inc = latest_scan_.angle_increment;
      range_min = latest_scan_.range_min;
      range_max = latest_scan_.range_max;
      scan_metrics = computeScanSectorMetrics(
          scan_ranges, angle_min, angle_inc, range_min, range_max, cfg_);
    }

    // V3 Nav2 MPPI passthrough when active and fresh
    if (planner_mode_ == PlannerMode::V3_MPPI_NAV2 &&
        has_nav2_cmd_ && (now_m - last_nav2_mono_) <= nav2_timeout_sec_) {
      // Still guard against immediate omni collision via V1 check
      const Twist2D nav2_clamped{
          detail::clampFinite(nav2_cmd_.vx, cfg_.vx_min, cfg_.vx_max),
          detail::clampFinite(nav2_cmd_.vy, -cfg_.vy_max, cfg_.vy_max),
          detail::clampFinite(nav2_cmd_.wz, -cfg_.wz_max, cfg_.wz_max)};
      if (scan_metrics.omni_min_m <= cfg_.omni_stop_distance_m) {
        publishCmd(Twist2D{}, "v3_mppi_nav2", scan_metrics.omni_min_m, true, {});
      } else {
        publishCmd(nav2_clamped, "v3_mppi_nav2", scan_metrics.omni_min_m, false, {});
      }
      return;
    }

    // Check tracking command freshness
    if (!has_cmd_ || (now_m - last_cmd_mono_) > cmd_timeout_sec_) {
      if(barrier_hold_) ++bc_.cmd;
      planner_.resetState();
      publishZeroAndStatus("cmd_timeout", scan_metrics.omni_min_m, false);
      return;
    }

    if (barrierBlocksMotion()) {
      planner_.resetState();
      publishZeroAndStatus(barrier_witness_.armed() ? "v2_barrier_hold" :
                           (closure_count_>=2 ? "v2_barrier_enrolling" : "v2_barrier_provisional"),
                           scan_metrics.omni_min_m, false);
      return;
    }

    const std::vector<ObstaclePoint2D>& extra_pts =
        (has_cloud_obs_ && (now_m - last_cloud_mono_) <= cloud_timeout_sec_)
            ? cloud_obs_pts_
            : empty_pts_;

    const std::vector<ObstaclePoint2D> static_obs = buildLocalObstaclePoints(
        scan_ranges, angle_min, angle_inc, range_min, range_max, extra_pts, cfg_);

    std::vector<DynamicObstacle2D> dyn_obs;
    if (has_clusters_ && (now_m - last_clusters_mono_) <= clusters_timeout_sec_) {
      dyn_obs = parseObstacleClustersJson(
          latest_clusters_json_, has_odom_, odom_x_, odom_y_, odom_yaw_);
    }

    const TargetGoal2D active_target =
        ((now_m - last_target_mono_) <= 0.60) ? target_ : TargetGoal2D{};

    const Twist2D curr_vel =
        (has_odom_ && (now_m - last_odom_mono_) <= 0.60)
            ? odom_vel_
            : Twist2D{std::numeric_limits<double>::quiet_NaN(),
                      std::numeric_limits<double>::quiet_NaN(),
                      std::numeric_limits<double>::quiet_NaN()};

    const PlannerMode active_mode =
        (planner_mode_ == PlannerMode::V3_MPPI_NAV2) ? PlannerMode::V2_DWA : planner_mode_;

    const DwaOutput out = planner_.compute(
        desired_cmd_, curr_vel, static_obs, dyn_obs, scan_metrics, active_target, active_mode);

    if(barrier_tf_) prior_guard_.selected(now().nanoseconds(),out.bypass_active,out.cmd.vy,desired_cmd_.vy);
    publishCmd(out.cmd, out.mode_used, out.min_clearance_m, out.bypass_active, out.trajectory);
  }

  void publishZeroAndStatus(const std::string& reason, double clearance, bool bypass) {
    if(barrier_tf_) prior_guard_.selected(now().nanoseconds(),false,0.,0.);
    publishCmd(Twist2D{}, reason, clearance, bypass, {});
  }

  void publishCmd(
      const Twist2D& cmd,
      const std::string& mode_label,
      double min_clearance,
      bool bypass_active,
      const std::vector<Pose2D>& traj) {
    geometry_msgs::msg::Twist tw;
    tw.linear.x = detail::clampFinite(cmd.vx, cfg_.vx_min, cfg_.vx_max);
    tw.linear.y = detail::clampFinite(cmd.vy, -cfg_.vy_max, cfg_.vy_max);
    tw.angular.z = detail::clampFinite(cmd.wz, -cfg_.wz_max, cfg_.wz_max);
    cmd_pub_->publish(tw);

    nav_msgs::msg::Path path;
    path.header.stamp = this->now();
    path.header.frame_id = base_frame_;
    path.poses.reserve(traj.size());
    for (const auto& p : traj) {
      geometry_msgs::msg::PoseStamped ps;
      ps.header = path.header;
      ps.pose.position.x = p.x;
      ps.pose.position.y = p.y;
      ps.pose.orientation.z = std::sin(0.5 * p.theta);
      ps.pose.orientation.w = std::cos(0.5 * p.theta);
      path.poses.push_back(ps);
    }
    plan_pub_->publish(path);

    std::ostringstream os;
    os << std::fixed << std::setprecision(3)
       << "{"
       << "\"mode\":\"" << mode_label << "\","
       << "\"vx\":" << tw.linear.x << ","
       << "\"vy\":" << tw.linear.y << ","
       << "\"wz\":" << tw.angular.z << ","
       << "\"bypass_active\":" << (bypass_active ? "true" : "false") << ","
       << "\"min_clearance_m\":" << (std::isfinite(min_clearance) ? min_clearance : 99.9)
       << "}";
    std_msgs::msg::String st;
    st.data = os.str();
    status_pub_->publish(st);
  }

  std::string tracking_cmd_topic_;
  std::string planning_cmd_topic_;
  std::string nav2_cmd_topic_;
  std::string scan_topic_;
  std::string odom_topic_;
  std::string target_topic_;
  std::string behavior_topic_;
  std::string obstacle_points_topic_;
  std::string obstacle_clusters_topic_;
  std::string local_plan_topic_;
  std::string status_topic_;
  std::string base_frame_;

  PlannerMode planner_mode_{PlannerMode::V2_DWA};
  double control_rate_hz_{20.0};
  double cmd_timeout_sec_{0.50};
  double scan_timeout_sec_{0.60};
  double cloud_timeout_sec_{0.60};
  double clusters_timeout_sec_{0.60};
  double nav2_timeout_sec_{0.50};
  bool require_behavior_active_{false};

  struct StampedPose { int64_t stamp; double x,y,yaw; Twist2D v; };
  std::deque<StampedPose> poses_;
  int64_t prior_checked_stamp_{0};
  double prior_x_{0},prior_y_{0};
  std::ostringstream traces_;
  const char* trace_stage_{"none"};
  int64_t trace_last_ns_{0},trace_last_reject_ns_{0},trace_pose_stamp_{0};
  unsigned trace_records_{0},trace_pending_{0};
  double trace_fit_{},trace_depth_{},trace_scan_yaw_{},trace_px_{},trace_py_{},trace_yaw_{};
  struct BarrierCloudDiag {
    uint64_t empty{},future{},tf{},expired{},overflow{},odom_time{},motion{},closed_scan{},layout{};
    uint64_t parsed{},points{},enroll{},open{},released{},behavior{},cmd{};
  } bc_;
  struct BarrierDiag {
    uint64_t odom{},travel{},displacement{},calls{},scans{},stale{},no_travel{},tf_fail{},tf_ok{};
    uint64_t tilt{},few{},flat{},heading{},geometry{},proof{},consistent{};
    int64_t prev{-1};
  } bd_;
  double next_diag_mono_{0.};
  std::string barrier_odom_frame_;
  std::unique_ptr<tf2_ros::Buffer> barrier_tf_;
  std::unique_ptr<tf2_ros::TransformListener> barrier_listener_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr raw_lidar_;
  template<class T> struct TimedSensor { typename T::ConstSharedPtr msg; int64_t ns; double received; };
  std::deque<TimedSensor<sensor_msgs::msg::LaserScan>> scan_queue_;
  std::deque<TimedSensor<sensor_msgs::msg::PointCloud2>> cloud_queue_;
  BarrierCloudWitness barrier_witness_;
  BypassPriorGuard prior_guard_{};
  BarrierPlaneSeed hold_seed_{};
  std::optional<double> ground_z_;
  bool barrier_hold_{false};
  int closure_count_{0};
  int64_t travel_stamp_{0},odom_stamp_{0},last_witness_scan_{0},last_closed_scan_{0};
  int64_t hold_stamp_{0},last_cloud_stamp_{0},raw_head_ns_{0};
  double travel_yaw_{0};

  PlannerConfig cfg_;
  DwaLocalPlanner planner_;

  Twist2D desired_cmd_{};
  double last_cmd_mono_{0.0};
  bool has_cmd_{false};

  Twist2D nav2_cmd_{};
  double last_nav2_mono_{0.0};
  bool has_nav2_cmd_{false};

  sensor_msgs::msg::LaserScan latest_scan_;
  double last_scan_mono_{0.0};
  bool has_scan_{false};

  double odom_x_{0.0};
  double odom_y_{0.0};
  double odom_yaw_{0.0};
  Twist2D odom_vel_{};
  double last_odom_mono_{0.0};
  bool has_odom_{false};

  TargetGoal2D target_{};
  double last_target_mono_{0.0};

  uint8_t behavior_state_{0};
  bool has_behavior_{false};

  std::vector<ObstaclePoint2D> cloud_obs_pts_;
  std::vector<ObstaclePoint2D> empty_pts_;
  double last_cloud_mono_{0.0};
  bool has_cloud_obs_{false};

  std::string latest_clusters_json_;
  double last_clusters_mono_{0.0};
  bool has_clusters_{false};

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr plan_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr tracking_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr nav2_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<go2_interfaces::msg::TargetState>::SharedPtr target_sub_;
  rclcpp::Subscription<go2_interfaces::msg::BehaviorState>::SharedPtr behavior_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr obs_pts_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr clusters_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace go2_navigation

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<go2_navigation::LocalPlannerNode>());
  rclcpp::shutdown();
  return 0;
}
