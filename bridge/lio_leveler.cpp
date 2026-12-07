// lio_leveler.cpp
// Super-LIO 输出的坐标系带着雷达 30° 俯装倾角（roll≈13°, pitch≈28°），
// 这里把 /lio/odom 与 /lio/cloud_world 一起旋转到水平坐标系，输出 *_level。
#include <cmath>
#include <string>

#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <nav_msgs/Odometry.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

class LioLeveler {
 public:
  LioLeveler() : pnh_("~") {
    pnh_.param("roll_deg", roll_deg_, 13.0);
    pnh_.param("pitch_deg", pitch_deg_, 28.0);
    buildRotation();
    odom_sub_ = nh_.subscribe("/lio/odom", 1, &LioLeveler::odomCb, this);
    cloud_sub_ = nh_.subscribe("/lio/cloud_world", 1, &LioLeveler::cloudCb, this);
    odom_pub_ = nh_.advertise<nav_msgs::Odometry>("/lio/odom_level", 1);
    cloud_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("/lio/cloud_level", 1);
    ROS_INFO("lio_leveler: roll=%.1f pitch=%.1f", roll_deg_, pitch_deg_);
  }

 private:
  void buildRotation() {
    const double r = roll_deg_ * M_PI / 180.0, p = pitch_deg_ * M_PI / 180.0;
    // R = Rx(-r) * Ry(-p)  （先俯仰后横滚，抵消安装倾角）
    const double cr = std::cos(-r), sr = std::sin(-r);
    const double cp = std::cos(-p), sp = std::sin(-p);
    // Ry(-p)
    double Ry[3][3] = {{cp, 0, sp}, {0, 1, 0}, {-sp, 0, cp}};
    // Rx(-r)
    double Rx[3][3] = {{1, 0, 0}, {0, cr, -sr}, {0, sr, cr}};
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j) {
        R_[i][j] = 0;
        for (int k = 0; k < 3; ++k) R_[i][j] += Rx[i][k] * Ry[k][j];
      }
  }

  void rotateVec(double& x, double& y, double& z) const {
    const double nx = R_[0][0] * x + R_[0][1] * y + R_[0][2] * z;
    const double ny = R_[1][0] * x + R_[1][1] * y + R_[1][2] * z;
    const double nz = R_[2][0] * x + R_[2][1] * y + R_[2][2] * z;
    x = nx; y = ny; z = nz;
  }

  void odomCb(const nav_msgs::Odometry::ConstPtr& in) {
    nav_msgs::Odometry out = *in;
    double px = in->pose.pose.position.x, py = in->pose.pose.position.y, pz = in->pose.pose.position.z;
    rotateVec(px, py, pz);
    out.pose.pose.position.x = px;
    out.pose.pose.position.y = py;
    out.pose.pose.position.z = pz;
    // 旋转四元数：q' = qR * q
    const auto& q = in->pose.pose.orientation;
    double qv[3] = {q.x, q.y, q.z};
    double rq[3];
    for (int i = 0; i < 3; ++i) rq[i] = R_[i][0] * qv[0] + R_[i][1] * qv[1] + R_[i][2] * qv[2];
    out.pose.pose.orientation.x = rq[0];
    out.pose.pose.orientation.y = rq[1];
    out.pose.pose.orientation.z = rq[2];
    odom_pub_.publish(out);
  }

  void cloudCb(const sensor_msgs::PointCloud2::ConstPtr& in) {
    pcl::PointCloud<pcl::PointXYZI> pc;
    pcl::fromROSMsg(*in, pc);
    for (auto& p : pc.points) {
      double x = p.x, y = p.y, z = p.z;
      rotateVec(x, y, z);
      p.x = static_cast<float>(x);
      p.y = static_cast<float>(y);
      p.z = static_cast<float>(z);
    }
    sensor_msgs::PointCloud2 out;
    pcl::toROSMsg(pc, out);
    out.header = in->header;
    cloud_pub_.publish(out);
  }

  ros::NodeHandle nh_, pnh_;
  ros::Subscriber odom_sub_, cloud_sub_;
  ros::Publisher odom_pub_, cloud_pub_;
  double roll_deg_{13.0}, pitch_deg_{28.0};
  double R_[3][3]{};
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "lio_leveler");
  LioLeveler node;
  ros::spin();
  return 0;
}
