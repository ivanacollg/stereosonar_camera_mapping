#!/usr/bin/env python3
"""Key frames expected from the bag (5 cm / 10 deg between odometry poses at the sonar stamps) against those fused."""
import sys

import numpy as np
import rosbag
from scipy.spatial.transform import Rotation

odom, pings = [], []
with rosbag.Bag(sys.argv[1]) as bag:
    for topic, msg, _ in bag.read_messages(["/odom", "/sonar_oculus_node/M750d/ping"]):
        if topic == "/odom":
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            yaw = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_euler("xyz")[2]
            odom.append([msg.header.stamp.to_sec(), p.x, p.y, p.z, yaw])
        else:
            pings.append(msg.header.stamp.to_sec())
odom = np.array(odom)
last, expected = None, 0
for stamp in pings:
    pose = odom[np.argmin(abs(odom[:, 0] - stamp))]
    if last is None:
        last = pose
        continue
    turn = (pose[4] - last[4] + np.pi) % (2 * np.pi) - np.pi
    if np.hypot(*(pose[1:3] - last[1:3])) > 0.05 or abs(turn) > np.radians(10):
        expected, last = expected + 1, pose
raw = np.load(sys.argv[2] + "/raw.npz")
np.save(sys.argv[2] + "/odom.npy", odom)
with open(sys.argv[2] + "/keyframes.txt", "w") as out:
    out.write(f"{expected} {len(raw['fused_stamps'])}\n")
path = np.linalg.norm(np.diff(odom[::40, 1:4], axis=0), axis=1).sum()
print(f"[demo] pings {len(pings)}, path {path:.2f} m, key frames expected {expected}, fused {len(raw['fused_stamps'])}, "
      f"clouds {len(raw['sizes'])}, map messages {len(raw['marker_wall'])}, occupied voxels {len(raw['voxels'])}")
