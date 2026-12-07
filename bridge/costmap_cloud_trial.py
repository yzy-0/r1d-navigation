#!/usr/bin/env python3
"""Use the LIO scan pose as the ray origin for an isolated ROS 1 costmap."""

import math

import message_filters
import numpy as np
import rospy
import tf2_ros
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs import point_cloud2
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Header
from tf.transformations import quaternion_matrix


class CostmapCloudTrial:
    def __init__(self):
        extrinsic = rospy.get_param("/lio/extrinsic/lidar_imu")
        if len(extrinsic) != 12 or not all(math.isfinite(x) for x in extrinsic):
            raise ValueError("Expected Super-LIO lidar-to-IMU translation and rotation")
        self.lidar_in_imu = np.array(extrinsic[:3])
        self.self_radius = rospy.get_param("~self_radius", 0.35)
        self.sensor_frame = rospy.get_param("~sensor_frame", "r1d_trial_lidar_origin")
        self.tf = tf2_ros.TransformBroadcaster()
        self.output = rospy.Publisher("~cloud", PointCloud2, queue_size=2)
        cloud = message_filters.Subscriber("/lio/cloud_world", PointCloud2, queue_size=4)
        odom = message_filters.Subscriber("/lio/odom", Odometry, queue_size=4)
        self.sync = message_filters.TimeSynchronizer([cloud, odom], queue_size=12)
        self.sync.registerCallback(self.on_scan)

    def on_scan(self, cloud, odom):
        if cloud.header.frame_id != "map" or odom.header.frame_id != "map":
            rospy.logwarn_throttle(5, "Expected paired cloud and LIO pose in map")
            return
        pose = odom.pose.pose
        p, q = pose.position, pose.orientation
        quaternion = np.array([q.x, q.y, q.z, q.w])
        if not np.isfinite(quaternion).all() or abs(np.linalg.norm(quaternion) - 1) > 0.01:
            return
        position = np.array([p.x, p.y, p.z])
        if not np.isfinite(position).all():
            return
        rotation = quaternion_matrix(quaternion)[:3, :3]
        origin = position + rotation @ self.lidar_in_imu
        points = np.array(list(point_cloud2.read_points(
            cloud, field_names=("x", "y", "z"), skip_nans=True
        )), dtype=np.float32).reshape(-1, 3)
        points = points[np.isfinite(points).all(axis=1)]
        relative = points - origin
        keep = np.sum(relative[:, :2] ** 2, axis=1) >= self.self_radius ** 2

        # The child has map-aligned axes and shares the physical ray origin.
        header = Header(stamp=cloud.header.stamp, frame_id=self.sensor_frame)
        transform = TransformStamped()
        transform.header.stamp = cloud.header.stamp
        transform.header.frame_id = "map"
        transform.child_frame_id = self.sensor_frame
        transform.transform.translation.x, transform.transform.translation.y, \
            transform.transform.translation.z = origin.tolist()
        transform.transform.rotation.w = 1.0
        self.tf.sendTransform(transform)
        self.output.publish(point_cloud2.create_cloud_xyz32(header, relative[keep]))


if __name__ == "__main__":
    rospy.init_node("r1d_costmap_cloud_trial")
    trial = CostmapCloudTrial()
    rospy.spin()
