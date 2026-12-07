// cloud_ground_filter.cpp
// 把 /lio/cloud_world 的地面点和自车点滤掉，输出与 G1 同构的 /map_pointcloud。
//  - 地面：LIO 坐标系中地面约 z = -0.15（雷达离地 0.15 m），默认在 -0.10 处切分
//  - 自车：以当前机器人位置为圆心、半径 self_radius 内的点丢弃（腰部/手臂反射）
#include <cmath>
#include <string>

#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <nav_msgs/Odometry.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

class GroundFilter {
 public:
  GroundFilter() : pnh_("~") {
    pnh_.param("z_cut", z_cut_, -0.10);
    pnh_.param("z_max", z_max_, 3.0);
    pnh_.param("self_radius", self_radius_, 0.35);
    pnh_.param("z_project", z_project_, 0.30);  // 与 G1 一致：压到固定高度
    pnh_.param<std::string>("input", input_, "/lio/cloud_world");
    pnh_.param<std::string>("odom", odom_, "/lio/odom");
    pnh_.param<std::string>("output", output_, "/map_pointcloud");

    odom_sub_ = nh_.subscribe(odom_, 1, &GroundFilter::odomCallback, this);
    sub_ = nh_.subscribe(input_, 1, &GroundFilter::callback, this);
    pub_ = nh_.advertise<sensor_msgs::PointCloud2>(output_, 1);
    ROS_INFO("ground_filter: %s -> %s (z_cut=%.2f, self_r=%.2f, odom=%s)",
             input_.c_str(), output_.c_str(), z_cut_, self_radius_, odom_.c_str());
  }

 private:
  void odomCallback(const nav_msgs::Odometry::ConstPtr& msg) {
    have_pose_ = true;
    rx_ = msg->pose.pose.position.x;
    ry_ = msg->pose.pose.position.y;
  }

  void callback(const sensor_msgs::PointCloud2::ConstPtr& msg) {
    pcl::PointCloud<pcl::PointXYZI> in;
    pcl::fromROSMsg(*msg, in);
    pcl::PointCloud<pcl::PointXYZI> out;
    out.header = in.header;
    out.points.reserve(in.points.size());
    const double r2 = self_radius_ * self_radius_;
    for (const auto& p : in.points) {
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
      if (p.z <= z_cut_ || p.z > z_max_) continue;
      if (have_pose_) {
        const double dx = p.x - rx_, dy = p.y - ry_;
        if (dx * dx + dy * dy < r2) continue;  // 自车
      }
      pcl::PointXYZI q = p;
      q.z = static_cast<float>(z_project_);  // 压平到固定高度（G1 的格式）
      out.points.push_back(q);
    }
    out.width = out.points.size();
    out.height = 1;
    out.is_dense = false;

    sensor_msgs::PointCloud2 omsg;
    pcl::toROSMsg(out, omsg);
    omsg.header = msg->header;
    pub_.publish(omsg);
  }

  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  ros::Subscriber sub_, odom_sub_;
  ros::Publisher pub_;
  double z_cut_{-0.10}, z_max_{3.0}, self_radius_{0.35}, z_project_{0.30};
  double rx_{0.0}, ry_{0.0};
  bool have_pose_{false};
  std::string input_, odom_, output_;
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "cloud_ground_filter");
  GroundFilter node;
  ros::spin();
  return 0;
}
