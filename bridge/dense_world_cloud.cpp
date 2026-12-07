// dense_world_cloud.cpp
// 用原始 L2 点云 + LIO 位姿，生成密集的世界坐标系障碍点云（压平到固定高度），
// 替代 LIO 自带的降采样 /lio/cloud_world（只有 ~400 点，G1 用的是 ~2800 点）。
#include <cmath>
#include <string>

#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <nav_msgs/Odometry.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

class DenseWorldCloud {
 public:
  DenseWorldCloud() : pnh_("~") {
    pnh_.param("z_project", z_project_, 0.30);
    pnh_.param("self_radius", self_radius_, 0.30);
    pnh_.param("range_max", range_max_, 15.0);
    pnh_.param("z_cut", z_cut_, -0.60);  // 丢掉明显低于地面的点
    pnh_.param<std::string>("input", input_, "/unilidar/cloud");
    pnh_.param<std::string>("output", output_, "/map_pointcloud_dense");
    sub_ = nh_.subscribe(input_, 1, &DenseWorldCloud::callback, this);
    odom_sub_ = nh_.subscribe("/lio/odom", 1, &DenseWorldCloud::odomCallback, this);
    pub_ = nh_.advertise<sensor_msgs::PointCloud2>(output_, 1);
    ROS_INFO("dense_world_cloud: %s + /lio/odom -> %s (z=%.2f, self=%.2f)",
             input_.c_str(), output_.c_str(), z_project_, self_radius_);
  }

 private:
  void odomCallback(const nav_msgs::Odometry::ConstPtr& msg) {
    const auto& p = msg->pose.pose.position;
    const auto& q = msg->pose.pose.orientation;
    x_ = p.x;
    y_ = p.y;
    const double siny = 2.0 * (q.w * q.z + q.x * q.y);
    const double cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
    yaw_ = std::atan2(siny, cosy);
    have_pose_ = true;
  }

  void callback(const sensor_msgs::PointCloud2::ConstPtr& msg) {
    if (!have_pose_) return;
    pcl::PointCloud<pcl::PointXYZI> in;
    pcl::fromROSMsg(*msg, in);
    pcl::PointCloud<pcl::PointXYZI> out;
    out.header.frame_id = "map";
    out.points.reserve(in.points.size());
    const double c = std::cos(yaw_), s = std::sin(yaw_);
    const double r2 = self_radius_ * self_radius_;
    for (const auto& p : in.points) {
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
      const double rng = std::sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
      if (rng < self_radius_ || rng > range_max_) continue;
      double z = p.z;
      if (z < z_cut_) continue;
      const double wx = x_ + c * p.x - s * p.y;
      const double wy = y_ + s * p.x + c * p.y;
      pcl::PointXYZI q;
      q.x = static_cast<float>(wx);
      q.y = static_cast<float>(wy);
      q.z = static_cast<float>(z_project_);
      q.intensity = p.intensity;
      out.points.push_back(q);
    }
    out.width = out.points.size();
    out.height = 1;
    out.is_dense = false;
    sensor_msgs::PointCloud2 omsg;
    pcl::toROSMsg(out, omsg);
    omsg.header.stamp = msg->header.stamp;
    omsg.header.frame_id = "map";
    pub_.publish(omsg);
  }

  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  ros::Subscriber sub_, odom_sub_;
  ros::Publisher pub_;
  double z_project_{0.30}, self_radius_{0.30}, range_max_{15.0}, z_cut_{-0.60};
  double x_{0}, y_{0}, yaw_{0};
  bool have_pose_{false};
  std::string input_, output_;
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "dense_world_cloud");
  DenseWorldCloud node;
  ros::spin();
  return 0;
}
