// r1d_bridge.cpp
// ROS1 <-> R1-D DDS 桥（R1-A-D 接口：rt/cmd_vel、rt/state_vel 均为归一化 [-1,1]）
//   ROS1 /cmd_vel (m/s, rad/s)  -> 归一化 -> DDS rt/cmd_vel
//   DDS rt/state_vel (归一化)   -> 物理量 -> /odom + /velocity
//   600ms 无新指令 -> 自动发零速
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>

#include <ros/ros.h>
#include <geometry_msgs/Twist.h>
#include <nav_msgs/Odometry.h>

#include <unitree/robot/channel/channel_factory.hpp>
#include <unitree/robot/channel/channel_publisher.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <unitree/idl/ros2/Twist_.hpp>

using unitree::robot::ChannelFactory;
using unitree::robot::ChannelPublisher;
using unitree::robot::ChannelSubscriber;
using DdsTwist = geometry_msgs::msg::dds_::Twist_;
using Clock = std::chrono::steady_clock;

static double nowSec() {
  return std::chrono::duration<double>(Clock::now().time_since_epoch()).count();
}

int main(int argc, char** argv) {
  ros::init(argc, argv, "r1d_bridge");
  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");

  const std::string iface = pnh.param<std::string>("iface", "eth10");
  // 物理限幅（ROS 侧，m/s 与 rad/s）
  const double max_vx = pnh.param("max_vx", 0.50);
  const double max_wz = pnh.param("max_wz", 0.60);
  // 机器人档位对应的物理上限（低0.5 / 中1.0 / 高1.5 m/s；角速度 1.2 rad/s）
  const double gear_vmax = pnh.param("gear_vmax", 1.00);
  const double max_wz_phys = pnh.param("max_wz_phys", 1.20);
  const double cmd_timeout = pnh.param("cmd_timeout", 0.60);

  ROS_INFO("r1d_bridge: iface=%s max_vx=%.2f max_wz=%.2f gear_vmax=%.2f wz_phys=%.2f",
           iface.c_str(), max_vx, max_wz, gear_vmax, max_wz_phys);

  ChannelFactory::Instance()->Init(0, iface);

  auto cmd_pub = std::make_shared<ChannelPublisher<DdsTwist>>("rt/cmd_vel");
  cmd_pub->InitChannel();

  std::atomic<double> state_vx{0.0}, state_wz{0.0};
  std::atomic<bool> have_state{false};
  auto state_sub = std::make_shared<ChannelSubscriber<DdsTwist>>("rt/state_vel");
  state_sub->InitChannel([&state_vx, &state_wz, &have_state, gear_vmax, max_wz_phys](const void* msg) {
    const auto* m = static_cast<const DdsTwist*>(msg);
    // 归一化 -> 物理量
    state_vx.store(m->linear().x() * gear_vmax);
    state_wz.store(m->angular().z() * max_wz_phys);
    have_state.store(true);
  }, 1);

  std::atomic<double> cmd_vx{0.0}, cmd_wz{0.0};
  std::atomic<double> last_cmd_time{0.0};

  auto cmd_sub = nh.subscribe<geometry_msgs::Twist>(
      "/cmd_vel", 10, [&](const geometry_msgs::Twist::ConstPtr& msg) {
        cmd_vx.store(std::clamp(msg->linear.x, -max_vx, max_vx));
        cmd_wz.store(std::clamp(msg->angular.z, -max_wz, max_wz));
        last_cmd_time.store(nowSec());
      });

  ros::Publisher odom_pub = nh.advertise<nav_msgs::Odometry>("/odom", 10);
  ros::Publisher vel_pub = nh.advertise<geometry_msgs::Twist>("/velocity", 10);

  // 50 Hz：物理量 -> 归一化 下发；超时归零
  DdsTwist out;
  ros::Timer cmd_timer = nh.createTimer(ros::Duration(0.02), [&](const ros::TimerEvent&) {
    const double age = nowSec() - last_cmd_time.load();
    const bool active = (last_cmd_time.load() > 0.0) && (age < cmd_timeout);
    out.linear().x(active ? cmd_vx.load() / gear_vmax : 0.0);
    out.linear().y(0.0);
    out.linear().z(0.0);
    out.angular().x(0.0);
    out.angular().y(0.0);
    out.angular().z(active ? cmd_wz.load() / max_wz_phys : 0.0);
    cmd_pub->Write(out);
  });

  // 30 Hz：速度积分成 /odom（仅作参考，导航用 /lio/odom）
  double x = 0.0, y = 0.0, yaw = 0.0;
  double last_t = nowSec();
  ros::Timer odom_timer = nh.createTimer(ros::Duration(1.0 / 30.0), [&](const ros::TimerEvent&) {
    const double t = nowSec();
    const double dt = std::max(0.0, t - last_t);
    last_t = t;
    if (!have_state.load()) return;

    const double vx = state_vx.load();
    const double wz = state_wz.load();
    yaw += wz * dt;
    x += vx * std::cos(yaw) * dt;
    y += vx * std::sin(yaw) * dt;

    ros::Time stamp = ros::Time::now();
    nav_msgs::Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = "odom";
    odom.child_frame_id = "base_link";
    odom.pose.pose.position.x = x;
    odom.pose.pose.position.y = y;
    odom.pose.pose.orientation.z = std::sin(yaw / 2.0);
    odom.pose.pose.orientation.w = std::cos(yaw / 2.0);
    odom.twist.twist.linear.x = vx;
    odom.twist.twist.angular.z = wz;
    odom_pub.publish(odom);

    geometry_msgs::Twist vel;
    vel.linear.x = vx;
    vel.angular.z = wz;
    vel_pub.publish(vel);
  });

  ROS_INFO("r1d_bridge ready: /cmd_vel(m/s) -> rt/cmd_vel(normalized); rt/state_vel -> /odom");
  ros::spin();

  DdsTwist zero;
  cmd_pub->Write(zero);
  return 0;
}
