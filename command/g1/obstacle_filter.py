#!/usr/bin/env python3
"""Suppress isolated L2 returns before G1 obstacle planning."""
import numpy as np
from scipy.spatial import cKDTree


class ObstacleFilter:
    def __init__(self):
        self.previous = None
        self.stamp = None

    def keep(self, points, stamp):
        xy = points[:, :2]
        if not len(xy):
            self.previous = None
            self.stamp = stamp
            return np.zeros(0, dtype=bool)
        nearby = cKDTree(xy).query_ball_point(xy, .13, return_length=True)
        dense = nearby >= 3
        keep = dense.copy()
        if self.previous is not None and 0 < stamp - self.stamp <= .30:
            # A pair can survive in a sparse scan if the previous scan corroborates it.
            pairs = nearby == 2
            if pairs.any() and len(self.previous):
                distance, _ = cKDTree(self.previous).query(xy[pairs], distance_upper_bound=.10)
                keep[pairs] = np.isfinite(distance)
        self.previous = xy[nearby >= 2]
        self.stamp = stamp
        return keep


def main():
    import rospy
    from sensor_msgs import point_cloud2
    from sensor_msgs.msg import PointCloud2, PointField

    rospy.init_node('r1d_g1_obstacle_filter')
    output = rospy.Publisher('/map_pointcloud', PointCloud2, queue_size=1)
    obstacle_filter = ObstacleFilter()
    fields = [PointField(name, index * 4, PointField.FLOAT32, 1)
              for index, name in enumerate(('x', 'y', 'z', 'intensity'))]

    def process(message):
        if message.header.frame_id != 'map' or message.header.stamp.is_zero():
            return
        stamp = message.header.stamp.to_sec()
        if obstacle_filter.stamp is not None and stamp <= obstacle_filter.stamp:
            obstacle_filter.previous = obstacle_filter.stamp = None
            return
        points = np.asarray(list(point_cloud2.read_points(
            message, field_names=('x', 'y', 'z', 'intensity'), skip_nans=True)), dtype=np.float32).reshape(-1, 4)
        points = points[np.isfinite(points[:, :3]).all(axis=1)]
        filtered = points[obstacle_filter.keep(points, stamp)]
        output.publish(point_cloud2.create_cloud(message.header, fields, filtered))

    subscriber = rospy.Subscriber('/r1d_g1/obstacles_raw', PointCloud2, process,
                                  queue_size=1, buff_size=2**20, tcp_nodelay=True)
    rospy.spin()


if __name__ == '__main__':
    main()
