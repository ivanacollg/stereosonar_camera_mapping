#!/usr/bin/env python3
"""Synthetic disk-on-a-pole seen from 12 poses: accurate high-confidence points on the true surface plus low-confidence
points on a wrong cylinder of disk width (the error the paper describes for the image expansion)."""
import sys
import time

import numpy as np
import rospy
import sensor_msgs.point_cloud2 as pc2
import tf2_ros
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header
from visualization_msgs.msg import MarkerArray

from evaluate_disk import report
from stereosonar_camera_merge import cfar

MODEL = (0.0, 0.0, 0.04, 0.2, 1.0, 1.05)
CONF = {"gpc": (20.0, 0.5), "gp": (100.0, 100.0)}


def view(rng, angle, conf):
    """Points of the half that faces the sensor, in the map frame, with noise variance 1/conf in the 4th column."""
    a = angle + rng.uniform(-1.2, 1.2, 1500)
    z = rng.uniform(0.6, 1.4, 1500)
    r = np.where((z > MODEL[4]) & (z < MODEL[5]), MODEL[3], MODEL[2])
    good = np.c_[r * np.cos(a), r * np.sin(a), z, np.full(1500, 1 / conf[0])]
    a = angle + rng.uniform(-1.2, 1.2, 1500)
    bad = np.c_[MODEL[3] * np.cos(a), MODEL[3] * np.sin(a), rng.uniform(0.6, 1.4, 1500), np.full(1500, 1 / conf[1])]
    return np.vstack((good, bad))


def run(mode, folder):
    rospy.init_node("synthetic")
    maps = []
    rospy.Subscriber("/occupied_cells_vis_array", MarkerArray, maps.append, queue_size=100)
    pub = rospy.Publisher("/sonar_camera_merge/cloud", PointCloud2, queue_size=100)
    caster = tf2_ros.TransformBroadcaster()
    while pub.get_num_connections() == 0:
        time.sleep(0.2)
    rng = np.random.default_rng(0)
    fields = [PointField(n, 4 * i, PointField.FLOAT32, 1) for i, n in enumerate(("x", "y", "z", "intensity"))]
    for k in range(12):
        angle = k * np.pi / 6
        origin = np.array([1.5 * np.cos(angle), 1.5 * np.sin(angle), 1.0])
        cloud = view(rng, angle, CONF[mode])
        cloud[:, :3] -= origin
        stamp = rospy.Time.now()
        tf = TransformStamped(header=Header(stamp=stamp, frame_id="map"), child_frame_id="base_link")
        tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = origin
        tf.transform.rotation.w = 1.0
        for _ in range(5):
            caster.sendTransform(tf)
            time.sleep(0.05)
        pub.publish(pc2.create_cloud(Header(stamp=stamp, frame_id="base_link"), fields, cloud))
        while len(maps) < k + 1:
            time.sleep(0.05)
    np.save(f"{folder}/{mode}.npy", np.array([[p.x, p.y, p.z] for m in maps[-1].markers for p in m.points]))


def check(folder):
    img = np.random.default_rng(0).uniform(5, 15, (300, 64)).astype(np.float32)
    img[150:154, 30:34] = 200
    peaks = np.asarray(cfar.soca(img, 20, 5, 3.0))
    hit = bool(peaks[151, 31]) and peaks.mean() < 0.05
    print("[demo] CFAR module finds the target:", hit)
    n_gpc, d_gpc = report("synthetic GPC (confidences 20 / 0.5)", np.load(folder + "/gpc.npy"), MODEL)
    n_gp, d_gp = report("synthetic GP (uniform confidence)", np.load(folder + "/gp.npy"), MODEL)
    good = hit and 0 < n_gpc < n_gp and d_gpc < d_gp and d_gpc <= 2.5
    print("[demo] RESULT:", "PASS" if good else "FAIL", "(synthetic data: checks the installation, not the paper)")
    return 0 if good else 1


if __name__ == "__main__":
    if sys.argv[1] == "run":
        run(sys.argv[2], sys.argv[3])
    else:
        sys.exit(check(sys.argv[2]))
