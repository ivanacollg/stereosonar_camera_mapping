#!/usr/bin/env python3
"""Print each criterion for the single-disk bag. Usage: check_tank.py <run with released confidences> <uniform run>

The limits were written before the first run of the replication. The distances are to a shape that we fitted, because the
authors' CAD model is not released. The other two fits are for information: they show how much C3 depends on the fit. In
one run the lowest cost gave a disk radius at the limit of the search (60 cm), which is wrong, so the shape of our first
run is also tried as the only start. The last fit uses a random sample of all fused points (fixed seed), to save time.
"""
import sys
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares

from evaluate_disk import distance, fit, report

SAMPLE = 10000
# Axis x, y (m, from a later run); pole and disk radius and z range of the disk as in docker/REPLICATION_LOG.md.
FIRST_RUN = (1.915, 0.183, 0.090, 0.249, 0.315, 0.438)
PAPER_VOXELS = 306 / 0.881844  # Table I, GPC SS RGB: inlier voxels / precision = 347
NODES = {"/stereo_merge_node", "/gpcoctomap_server"}


def load(folder):
    raw = np.load(folder / "raw.npz")
    expected, fused = map(int, (folder / "keyframes.txt").read_text().split())
    alive = NODES <= set((folder / "nodes_at_end.txt").read_text().split())
    return raw["points"].astype(float), raw["voxels"], expected, fused, alive


def near_first_run(points):
    return least_squares(distance, FIRST_RUN, args=(points,), loss="soft_l1", f_scale=0.02).x


def compare(points, maps, title, model):
    print(f"[check] {title}: {len(points)} points, median residual {100 * np.median(distance(model, points)):.2f} cm, pole "
          f"radius {100 * model[2]:.1f} cm, disk radius {100 * model[3]:.1f} cm")
    if model[3] > 0.59:
        print("[check] WARNING: the disk radius is at the limit of the search, this shape is not the real disk")
    return [report(name, voxels, model) for name, voxels in maps]


def main():
    points, gpc_map, expected, fused, alive = load(Path(sys.argv[1]))
    _, gp_map, _, _, gp_alive = load(Path(sys.argv[2]))
    maps = (("released confidences (GPC)", gpc_map), ("uniform confidence (GP)", gp_map))
    stereo = np.isclose(points[:, 3], 1 / 20, atol=1e-4)
    sonar = points[stereo, :3]
    (n_gpc, d_gpc), (n_gp, d_gp) = compare(sonar, maps, "fit to the stereo-sonar points (used for C2 to C4)", fit(sonar))
    low, high = 0.7 * PAPER_VOXELS, 1.3 * PAPER_VOXELS
    results = [
        ("C1", f"at least 95 % of the key frames fused, nodes alive: {fused} of {expected}",
         fused >= 0.95 * expected and alive and gp_alive),
        ("C2", f"GPC voxels in the box between {low:.0f} and {high:.0f} (paper 347): {n_gpc}", low <= n_gpc <= high),
        ("C3", f"GPC mean distance to our fitted shape at most 2.5 cm: {d_gpc:.2f} cm", d_gpc <= 2.5),
        ("C4", f"GPC has fewer voxels and a lower distance than GP: {n_gpc} / {n_gp}, {d_gpc:.2f} / {d_gp:.2f} cm",
         n_gpc < n_gp and d_gpc < d_gp),
    ]
    for name, text, good in results:
        print(f"[check] {name} {'PASS' if good else 'FAIL'}: {text}")
    print("[check] for information, not judged:")
    some = points[np.random.default_rng(0).choice(len(points), min(SAMPLE, len(points)), replace=False), :3]
    for title, data, model in (("same points, started from the shape of our first run", sonar, near_first_run(sonar)),
                               ("fit to a sample of all fused points", some, fit(some))):
        (_, d_gpc), (_, d_gp) = compare(data, maps, title, model)
        print(f"[check] with this fit C3 would {'pass' if d_gpc <= 2.5 else 'FAIL'} ({d_gpc:.2f} cm, uniform {d_gp:.2f} cm)")
    passed = all(good for _, _, good in results)
    print("[check] RESULT:", "PASS" if passed else "FAIL")
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
