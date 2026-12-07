#include <cmath>
#include <string>

#include <geometry_msgs/TwistStamped.h>
#include <ros/ros.h>
#include <unitree/idl/ros2/Twist_.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>

int main(int argc, char** argv) {
  ros::init(argc, argv, "r1d_state_feedback");
  ros::NodeHandle node;
  ros::NodeHandle params("~");
  const auto iface = params.param<std::string>("iface", "eth10");
  const auto frame = params.param<std::string>("frame_id", "base_link");
  double gear_vmax = 0.0;
  if (!params.getParam("gear_vmax", gear_vmax) ||
      (gear_vmax != 0.5 && gear_vmax != 1.0 && gear_vmax != 1.5)) {
    ROS_FATAL("Set ~gear_vmax to the actual chassis gear limit: 0.5, 1.0, or 1.5 m/s");
    return 2;
  }

  using DdsTwist = geometry_msgs::msg::dds_::Twist_;
  auto output = node.advertise<geometry_msgs::TwistStamped>("r1d_feedback/twist", 10);
  unitree::robot::ChannelFactory::Instance()->Init(0, iface);
  unitree::robot::ChannelSubscriber<DdsTwist> feedback("rt/state_vel");
  feedback.InitChannel([&](const void* raw) {
    const auto& state = *static_cast<const DdsTwist*>(raw);
    const double vx = state.linear().x();
    const double wz = state.angular().z();
    if (!std::isfinite(vx) || !std::isfinite(wz) ||
        std::abs(vx) > 1.0 || std::abs(wz) > 1.0) {
      ROS_WARN_THROTTLE(2.0, "Dropping invalid normalized chassis speed");
      return;
    }
    geometry_msgs::TwistStamped message;
    message.header.stamp = ros::Time::now();
    message.header.frame_id = frame;
    message.twist.linear.x = vx * gear_vmax;
    message.twist.angular.z = wz * 1.2;
    output.publish(message);
  }, 1);
  ros::spin();
  return 0;
}
