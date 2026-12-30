#!/usr/bin/env python3
"""Compare voxel maps of the single-disk tank with a disk-plus-pole model fitted to the stereo-sonar points.

The model is a stand-in for the authors' CAD model, which is not released.
Usage: evaluate_disk.py <run dir with the points for the fit> <run dir> [<run dir> ...]
"""
import sys

import numpy as np
from scipy.optimize import least_squares

VOXEL, BOX = 0.025, 0.5


def distance(par, pts):
    """Distance to the surface of a vertical pole joined with a coaxial disk."""
    x, y, r_pole, r_disk, z_low, z_high = par
    rho = np.hypot(pts[:, 0] - x, pts[:, 1] - y)
    d_r, d_z = rho - r_disk, abs(pts[:, 2] - (z_low + z_high) / 2) - (z_high - z_low) / 2
    disk = np.hypot(np.maximum(d_r, 0), np.maximum(d_z, 0)) + np.minimum(np.maximum(d_r, d_z), 0)
    return np.abs(np.minimum(rho - r_pole, disk))


def fit(pts):
    """Robust fit from several starts; the start of the axis is the median of the points."""
    axis, best = np.median(pts[:, :2], axis=0), None
    heights = np.percentile(pts[:, 2], [10, 30, 50, 70, 90])
    low = [axis[0] - 1, axis[1] - 1, 0.01, 0.05, pts[:, 2].min() - 0.1, pts[:, 2].min() - 0.1]
    high = [axis[0] + 1, axis[1] + 1, 0.15, 0.6, pts[:, 2].max() + 0.1, pts[:, 2].max() + 0.2]
    for z in heights:
        for r_disk in (0.15, 0.3):
            for off in ((0, 0), (0.1, 0), (-0.1, 0), (0, 0.1), (0, -0.1)):
                start = [axis[0] + off[0], axis[1] + off[1], 0.04, r_disk, z - 0.03, z + 0.03]
                sol = least_squares(distance, start, args=(pts,), loss="soft_l1", f_scale=0.02, bounds=(low, high))
                if best is None or sol.cost < best.cost:
                    best = sol
    return best.x


def report(name, voxels, par):
    near = np.hypot(voxels[:, 0] - par[0], voxels[:, 1] - par[1]) <= BOX
    dist = distance(par, voxels[near]) * 100
    if not len(dist):
        print(f"[eval] {name}: no voxel in the box")
        return 0, np.inf
    print(f"[eval] {name}: voxels all {len(voxels)}, in box {len(dist)}, mean {dist.mean():.2f} cm, "
          f"RMSE {np.sqrt((dist ** 2).mean()):.2f} cm, SD {dist.std():.2f} cm, "
          f"within 2.5 cm {100 * (dist <= 2.5).mean():.1f} %, within 5 cm {100 * (dist <= 5).mean():.1f} %")
    return len(dist), dist.mean()


if __name__ == "__main__":
    ref = np.load(sys.argv[1] + "/raw.npz")["points"]
    ref = ref[np.isclose(ref[:, 3], 1 / 20, atol=1e-4), :3].astype(float)
    model = fit(ref)
    print("[eval] fit to", len(ref), "stereo-sonar points; median residual %.2f cm" % (100 * np.median(distance(model, ref))))
    print("[eval] model x %.3f y %.3f r_pole %.3f r_disk %.3f z_low %.3f z_high %.3f m" % tuple(model))
    for folder in sys.argv[2:]:
        report(folder.rstrip("/").split("/")[-1], np.load(folder + "/raw.npz")["voxels"], model)
