// cloud_to_scan.cpp
// 把世界系点云切片成 2D LaserScan（供 AMCL / 二维导航使用）。
// 只保留 z ∈ [z_min, z_max] 的点（滤掉地面与天花板），按角度取最近距离。
#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/LaserScan.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

class CloudToScan {
 public:
  CloudToScan() : pnh_("~") {
    pnh_.param("z_min", z_min_, 0.05);
    pnh_.param("z_max", z_max_, 0.80);
    pnh_.param("range_min", range_min_, 0.25);
    pnh_.param("range_max", range_max_, 12.0);
    pnh_.param("bins", bins_, 720);
    pnh_.param<std::string>("input", input_, "/lio/cloud_world");
    pnh_.param<std::string>("output", output_, "/scan");
    pnh_.param<std::string>("frame", frame_, "map");
    sub_ = nh_.subscribe(input_, 1, &CloudToScan::callback, this);
    pub_ = nh_.advertise<sensor_msgs::LaserScan>(output_, 1);
    ROS_INFO("cloud_to_scan: %s -> %s (z %.2f..%.2f, bins %d)",
             input_.c_str(), output_.c_str(), z_min_, z_max_, bins_);
  }

 private:
  void callback(const sensor_msgs::PointCloud2::ConstPtr& msg) {
    pcl::PointCloud<pcl::PointXYZI> pc;
    pcl::fromROSMsg(*msg, pc);

    const double angle_inc = 2.0 * M_PI / bins_;
    std::vector<float> ranges(bins_, std::numeric_limits<float>::infinity());

    for (const auto& p : pc.points) {
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
      if (p.z < z_min_ || p.z > z_max_) continue;
      const double r = std::hypot(p.x, p.y);
      if (r < range_min_ || r > range_max_) continue;
      double a = std::atan2(p.y, p.x);
      if (a < 0) a += 2.0 * M_PI;
      int idx = static_cast<int>(a / angle_inc) % bins_;
      if (r < ranges[idx]) ranges[idx] = static_cast<float>(r);
    }

    sensor_msgs::LaserScan scan;
    scan.header = msg->header;
    scan.header.frame_id = frame_;
    scan.angle_min = 0.0f;
    scan.angle_max = static_cast<float>(2.0 * M_PI - angle_inc);
    scan.angle_increment = static_cast<float>(angle_inc);
    scan.time_increment = 0.0f;
    scan.scan_time = 0.1f;
    scan.range_min = static_cast<float>(range_min_);
    scan.range_max = static_cast<float>(range_max_);
    scan.ranges = ranges;
    pub_.publish(scan);
  }

  ros::NodeHandle nh_, pnh_;
  ros::Subscriber sub_;
  ros::Publisher pub_;
  double z_min_, z_max_, range_min_, range_max_;
  int bins_;
  std::string input_, output_, frame_;
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "cloud_to_scan");
  CloudToScan node;
  ros::spin();
  return 0;
}
