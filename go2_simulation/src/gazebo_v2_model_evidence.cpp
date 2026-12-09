// Acceptance evidence only: physical state sampled at the end of an actual
// Gazebo Classic world iteration. Not subscribed to by robot control.
#include <cstdint>
#include <gazebo/common/Console.hh>
#include <memory>
#include <utility>

#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/Model.hh>
#include <gazebo/physics/World.hh>
#include <gazebo_ros/node.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <go2_interfaces/msg/v2_model_sample.hpp>
#include <rclcpp/qos.hpp>

namespace gazebo {
class V2ModelEvidence final : public WorldPlugin {
 public:
  void Load(physics::WorldPtr world, sdf::ElementPtr sdf) override {
    world_ = std::move(world);
    node_ = gazebo_ros::Node::Get(sdf);
    if (!node_) {
      gzerr << "V2 model evidence publisher could not initialize ROS node\n";
      return;
    }
    publisher_ = node_->create_publisher<Sample>("/v2/evidence/model_samples",
        rclcpp::QoS(rclcpp::KeepLast(128)).reliable().durability_volatile());
    update_ = event::Events::ConnectWorldUpdateEnd([this] { OnStep(); });
  }

 private:
  using Sample = go2_interfaces::msg::V2ModelSample;
  void OnStep() {
    const auto time = world_->SimTime();
    const auto ns = static_cast<std::int64_t>(time.sec)*1000000000LL + time.nsec;
    // Never manufacture missing ticks or repeat paused-world snapshots. On
    // reset, publish the actual new timestamp; consumers must reject rewind.
    if (has_stamp_ && ns >= last_ns_ && ns-last_ns_ < 20000000LL) return;
    has_stamp_ = true;
    last_ns_ = ns;
    Sample out;
    out.stamp.sec = time.sec;
    out.stamp.nanosec = static_cast<std::uint32_t>(time.nsec);
    out.sequence = ++sequence_;
    const auto models = world_->Models();
    out.name.reserve(models.size());
    out.pose.reserve(models.size());
    for (const auto & model : models) {
      const auto p = model->WorldPose();
      geometry_msgs::msg::Pose pose;
      pose.position.x = p.Pos().X(); pose.position.y = p.Pos().Y(); pose.position.z = p.Pos().Z();
      pose.orientation.x = p.Rot().X(); pose.orientation.y = p.Rot().Y();
      pose.orientation.z = p.Rot().Z(); pose.orientation.w = p.Rot().W();
      out.name.push_back(model->GetName());
      out.pose.push_back(pose);
    }
    publisher_->publish(out);
  }

  physics::WorldPtr world_;
  gazebo_ros::Node::SharedPtr node_;
  rclcpp::Publisher<Sample>::SharedPtr publisher_;
  std::int64_t last_ns_ = 0;
  std::uint64_t sequence_ = 0;
  bool has_stamp_ = false;
  // Destroy callback connection before world, publisher or node.
  event::ConnectionPtr update_;
};
GZ_REGISTER_WORLD_PLUGIN(V2ModelEvidence)
}  // namespace gazebo
