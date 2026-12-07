// grid_cloud_fix.cpp
// 修复 /grid_map/occupancy 的 row_step 与宽度不一致问题，重新序列化为合法 PointCloud2
// 输出 /grid_map/occupancy_view 供 RViz 显示（不参与规划）。
#include <string>

#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

class GridCloudFix {
 public:
  GridCloudFix() : pnh_("~") {
    pnh_.param<std::string>("input", input_, "/grid_map/occupancy");
    pnh_.param<std::string>("output", output_, "/grid_map/occupancy_view");
    sub_ = nh_.subscribe(input_, 1, &GridCloudFix::callback, this);
    pub_ = nh_.advertise<sensor_msgs::PointCloud2>(output_, 1);
    ROS_INFO("grid_cloud_fix: %s -> %s", input_.c_str(), output_.c_str());
  }

 private:
  void callback(const sensor_msgs::PointCloud2::ConstPtr& msg) {
    pcl::PointCloud<pcl::PointXYZI> in;
    pcl::fromROSMsg(*msg, in);
    pcl::PointCloud<pcl::PointXYZI> out;
    out.header = in.header;
    out.points = in.points;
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
  ros::Subscriber sub_;
  ros::Publisher pub_;
  std::string input_, output_;
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "grid_cloud_fix");
  GridCloudFix node;
  ros::spin();
  return 0;
}
