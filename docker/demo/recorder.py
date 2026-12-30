#!/usr/bin/env python3
"""Save every merged cloud (map frame), the last occupied-voxel message and wall times to <dir>/raw.npz."""
import sys
import time

import numpy as np
import rospy
import sensor_msgs.point_cloud2 as pc2
import tf2_ros
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CompressedImage, PointCloud2
from visualization_msgs.msg import MarkerArray


class Recorder:
    def __init__(self):
        self.clouds, self.poses, self.stamps = [], [], []
        self.cloud_wall, self.marker_wall, self.marker_count, self.fused_stamps = [], [], [], []
        self.voxels = np.zeros((0, 3))
        self.buffer = tf2_ros.Buffer(rospy.Duration(3600))
        self.listener = tf2_ros.TransformListener(self.buffer)
        rospy.Subscriber("/sonar_camera_merge/cloud", PointCloud2, self.on_cloud, queue_size=100)
        rospy.Subscriber("/sonar_camera_merge/segmented_img/compressed", CompressedImage, self.on_image, queue_size=100)
        rospy.Subscriber("/occupied_cells_vis_array", MarkerArray, self.on_map, queue_size=100)

    def on_image(self, msg):
        self.fused_stamps.append(msg.header.stamp.to_sec())

    def on_cloud(self, msg):
        self.cloud_wall.append(time.time())
        try:
            t = self.buffer.lookup_transform("map", msg.header.frame_id, msg.header.stamp, rospy.Duration(5)).transform
        except tf2_ros.TransformException as err:
            print("tf", err)
            return
        pts = np.array(list(pc2.read_points(msg)), dtype=np.float32).reshape(-1, 4)
        rot = Rotation.from_quat([t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w]).as_matrix()
        origin = np.array([t.translation.x, t.translation.y, t.translation.z])
        pts[:, :3] = pts[:, :3] @ rot.T + origin
        self.clouds.append(pts)
        self.poses.append(np.r_[origin, t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w])
        self.stamps.append(msg.header.stamp.to_sec())

    def on_map(self, msg):
        self.voxels = np.array([[p.x, p.y, p.z] for m in msg.markers for p in m.points]).reshape(-1, 3)
        self.marker_wall.append(time.time())
        self.marker_count.append(len(self.voxels))

    def save(self, folder):
        sizes = [len(c) for c in self.clouds]
        np.savez_compressed(
            folder + "/raw.npz", voxels=self.voxels, sizes=sizes, poses=self.poses, stamps=self.stamps,
            points=np.concatenate(self.clouds) if sizes else np.zeros((0, 4)), fused_stamps=self.fused_stamps,
            cloud_wall=self.cloud_wall, marker_wall=self.marker_wall, marker_count=self.marker_count)
        print("clouds", len(sizes), "fused", len(self.fused_stamps), "map updates", len(self.marker_wall),
              "voxels", len(self.voxels))


if __name__ == "__main__":
    rospy.init_node("recorder")
    rec = Recorder()
    rospy.spin()
    rec.save(sys.argv[1])
