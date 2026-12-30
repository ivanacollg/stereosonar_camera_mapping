---
venue: ICRA
year: 2026
repo: ivanacollg__stereosonar_camera_mapping
url: https://github.com/ivanacollg/stereosonar_camera_mapping
commit: eb90183
paper: "Towards Versatile Opti-Acoustic Sensor Fusion and Volumetric Mapping for Safe Underwater Navigation"
languages: Python, C++
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, .dockerignore, docker/fetch_data.sh, docker/demo/ (entry.sh, run_synthetic.sh, synthetic.py, run_tank.sh, check_tank.py, run_real.sh, real.launch, recorder.py, count_keyframes.py, evaluate_disk.py)
base_image: ros:noetic-ros-base-focal
gpu_required: "no"
data: "downloaded: the authors' two sample bags and two YOLO11n-seg weights, 206 MB, public Google Drive; the default demo is synthetic"
demo: "default: offline synthetic check of the mapping server and the CFAR module; run_real.sh: complete pipeline on the authors' bags"
run_command: docker build -t osrr/ivanacollg__stereosonar_camera_mapping:demo . && docker run --rm --init osrr/ivanacollg__stereosonar_camera_mapping:demo
result: partial
result_detail: "Partial after review: distances are to our own fitted model, not to the unreleased CAD model, and only one of the two disk cases was available. Single-disk bag: 424 occupied voxels near the structure (paper 347, derived), mean distance 1.66 cm to a fitted disk-plus-pole model (paper MAE 1.17 cm to the CAD model, not released); with uniform confidence 1485 voxels and 6.93 cm (paper 1258 and 6.60 cm); marina bag 236/236 key frames, map of 22362 voxels, qualitative only"
fixes: "no upstream file changed; pinned Python 3.8 versions of torch, ultralytics and open3d; created the hard-coded output folder /home/ivana-rfal; models folder linked to the data volume; ROS_HOSTNAME=localhost for containers without network"
image_size: 6.6 GB
build_minutes: 5
work_minutes: 45
date: "2026-12-29"
---

## Summary
The released ROS 1 code runs unmodified on both released bags with the released weights and parameters. On the single-disk
tank bag the map shows the disk and the pole, and the effect claimed in the paper appears: weighting the points by
confidence gives a much smaller and cleaner map than the same Gaussian-process mapping with uniform noise. The numbers are
close to Table I, but the distances are to a model that I fitted, because the CAD model is not released. All four
conditions of a criterion written before the first run were met. Three of the five methods, the double-disk case and
the marina comparison were not reproduced.

## Repository
- `stereosonar_camera_merge` (Python and a pybind11 CFAR module) fuses two sonars, camera and odometry; `gpcoctomap` (C++) maps; `sonar_oculus` holds messages.
- Released data: `single_disk_example.bag` (34 MB, 30 s), `stereo_sample_marina.bag` (160 MB, 185 s), `tank_disks.pt`, `marina.pt`.
- Not found in the repository, its branches or the Drive folder: double-disk bag, CAD model, evaluation script, code of the baselines.

## Steps
1. Read paper and code. In Tables I and II, MAE is larger than RMSE, which is impossible in one unit. RMSE² = SD² + (MAE/10)² holds
   for all ten rows (to 0.0001), so MAE is in a unit ten times smaller than RMSE and SD. With 2.5 cm voxels, MAE in cm and
   RMSE and SD in dm is the plausible reading: for GPC SS RGB, MAE 1.17 cm and RMSE 1.58 cm.
2. Inlier voxels divided by precision gives the total voxels in the authors' box: 306/0.8818 = 347 (GPC SS RGB), 450/0.3577 = 1258 (GP SS RGB). The inlier threshold is not stated.
3. Wrote the criterion (before any run, unchanged): C1 at least 95 % of the expected key frames fused in both bags, no node dies;
   C2 GPC voxels within 0.5 m of the pole axis within ±30 % of 347; C3 their mean distance to the fitted model at most 2.5 cm;
   C4 fewer voxels and lower mean distance than GP SS RGB. Two GPC runs; the first is judged.
4. Built the image. The first demo run hung: `roscore` could not resolve the host name with `--network none`. Fixed with `ROS_HOSTNAME=localhost`, and the wait is now bounded.
5. Played the bags at 0.2 times real time, CPU only (2 cores), and compared fused key frames with the number expected from the odometry.
6. GP SS RGB: `conf_ss = conf_s = conf_e = 100`, set as ROS parameters. The code uses 1/conf as the noise of each point, so all get 0.01, the paper's σn². This is my reading of the baseline, not the authors' configuration.
7. Fitted a vertical pole with one coaxial disk (6 parameters, robust) to the stereo-sonar points that enter the mapper, not to a map.

## Result
| Single disk | Voxels in box | Mean distance (cm) | RMSE (cm) | Within 2.5 cm |
| --- | --- | --- | --- | --- |
| Paper GPC SS RGB (Table I, CAD) | 347 (306 inliers) | 1.17 | 1.58* | 88.2 % (threshold not stated) |
| Ours, run 1 (judged, fitted model) | 424 | 1.66 | 2.06 | 76.7 % |
| Ours, run 2 | 406 | 1.73 | 2.33 | 74.9 % |
| Paper GP SS RGB (Table I, CAD) | 1258 (450 inliers) | 6.60 | 8.82* | 35.8 % (threshold not stated) |
| Ours, uniform confidence | 1485 | 6.93 | 9.24 | 36.6 % |

\* Table value multiplied by 10, see step 1. C1: 29 of 29 key frames in run 1 and 236 of 236 in the marina. C2, C3 and C4 met.

- Runs 2 and GP fused 30 key frames instead of 29: the topic synchroniser depends on message timing. The two GPC maps share 56 % of their voxels (intersection over union).
- Fitted model: pole radius 9.0 cm, disk radius 24.9 cm, disk from z = 0.315 to 0.438 m; median residual of the fitted points 1.0 cm.
- Marina: a line of separate vertical piles about 14 m long, 22362 occupied voxels. In 8 frames nothing was segmented and the node used sonar alone. No numbers in the paper to compare with.
- Mapping time, information only: 0.145 ± 0.056 s (single disk, 14 updates) and 0.221 ± 0.085 s (marina, 114 updates), wall time from cloud
  to map message, measured by a separate node at machine load 1 to 3.5. Table III: 0.056 and 0.097 s on an i9. Not the same measurement.

Default demo (synthetic clouds of my own; it checks the installation, not the paper): GPC 302 voxels, mean 1.03 cm; uniform 1826 voxels, mean 9.94 cm; `[demo] RESULT: PASS`.

## How to reproduce
```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/ivanacollg__stereosonar_camera_mapping.git
cd ivanacollg__stereosonar_camera_mapping
I=osrr/ivanacollg__stereosonar_camera_mapping:demo
docker build -t $I . && docker run --rm --init $I            # offline check
bash docker/fetch_data.sh <data>; mkdir -p <out>; chmod 777 <out>
R="docker run --rm --init --network none -v <data>:/data:ro -v <out>:/out $I"
$R run_real.sh tank_disks single_disk_example.bag gpc tank_gpc   # about 3 min each
$R run_real.sh tank_disks single_disk_example.bag gp tank_gp
$R bash -c 'cd /out && python3 $DEMO/evaluate_disk.py tank_gpc tank_gpc tank_gp'
$R run_real.sh marina stereo_sample_marina.bag gpc marina_gpc    # about 16 min
```

## Limitations / notes
- The fitted model shows that the map agrees with a simple shape seen by the same sonars. It cannot show errors of calibration, scale or odometry. It also favours GPC, which trusts the points used for the fit most. The voxel counts do not depend on this, except for the position of the box.
- The model pole has no ends, so voxels above or below the real structure are not penalised. The uniform map reaches 0.6 m lower than the GPC map.
- It is not known whether the released bag is the complete run of Table I.
- The mapper inserts a cloud only after 0.1 m or 0.2 rad of motion (14 of 29 clouds here), while the paper gives 5 cm or 10°.
- `gpcoctomap_server` measures its time with ROS time, which is bag time under `/use_sim_time`; its `noise` parameter has no effect.
- Mapper compiled in Release mode; the README's `catkin build` sets no build type. The bags carry no licence statement, so they are downloaded and not redistributed.
- Review: recomputed from the saved maps with our own code. Voxel counts (424, 406, 1485) and distances to the fitted model (1.67, 1.74, 6.94 cm) match, and the relation between MAE, RMSE and SD holds for all ten table rows. **The distances depend on the fit.** When the same shape is fitted to all fused points instead of only the stereo-sonar points, GPC is 2.71 cm (run 2: 2.51) and uniform confidence 3.41 cm: the order stays, but the gap is much smaller and C3 (2.5 cm) would be missed. The label follows the criterion as written, which named the stereo-sonar points; the voxel counts are the stronger evidence, and the closeness of the distances to Table I should not be read as confirmation of its accuracy figures.

## Reviewer note (2026-12-29)

The result was changed from `success` to `partial`. The complete pipeline runs on both released bags, and the preset criterion was met, but its distances are to a shape that we fitted ourselves, because the CAD model is not released. With another fit of the same shape, the 2.5 cm condition would fail. Only two of the five methods and one of the two disk cases of the tables were run, and the bag of the second case is not released.

## Test of this branch
On 2026-12-30 the image was built again on a second computer, and everything ran on 2 CPU cores with 24 GB of memory, without a
GPU. New in the branch: `run_tank.sh` makes both tank runs, and `check_tank.py` prints each criterion. The limits of the
criterion and the fitting method are those of the log above.

| Single disk | GPC voxels | GPC mean distance (cm) | Uniform voxels | Uniform mean distance (cm) |
| --- | --- | --- | --- | --- |
| Paper, Table I (CAD model) | 347 | 1.17 | 1258 | 6.60 |
| First pair | 418 | 1.92 (1.64 with the shape of the log) | 1687 | 8.78 (8.54) |
| Final test, fresh clone | 424 | 1.66 | 1527 | 7.86 |

- C1 to C4 passed in both pairs, and the two commands ended with `RESULT: PASS`. The offline check gave the same numbers as before.
- **The fit is weak.** In the first pair the lowest cost belonged to a disk radius of 60 cm, the limit of our search, which is
  wrong. A second minimum, with a disk of 25.4 cm, had nearly the same cost. The method was not changed. The script now prints a
  warning and, for information, the distances for the shape of the first run.
- Fit to a sample of all fused points, for information: 2.39 and 2.30 cm (GPC), 3.56 and 4.19 cm (uniform). These two fits
  also ended at the limit of 60 cm, so they say little.
- Marina: 235 of 236 key frames, 114 map updates, 22431 voxels.

Changes tried in a copy inside the container (one run each; distances to one common shape, for which the released code
has 418 voxels and 1.64 cm in the first pair):

| Change | GPC voxels | Mean distance (cm) |
| --- | --- | --- |
| `verticalAperture` 20 instead of 30 degrees in `stereosonarRGB.py` | 273 | 1.78 |
| Mapper inserts every key frame (thresholds 0.1 m and 0.2 rad set to 0) | 532 | 1.84 |
| Both, as we read the paper | 377 (uniform: 2194) | 2.39 (uniform: 8.46) |
| 0.15 m instead of 0.30 m vertical offset between sonar and camera | 352 | 2.32 |

- With the offset of the paper (0.15 m) fewer stereo-sonar points fall into the segmented region (20814 instead of 28444), so
  the released 0.30 m seems right for this bag.
- Without a build type, as in the README, one map update takes 0.86 s instead of 0.10 s (wall time from cloud to map message),
  and 13 instead of 14 or 15 clouds were inserted, with 361 voxels.
- Without the folder `/home/ivana-rfal` the server aborts at exit (`pcl::IOException`, exit code 134).

Points of the log that are no fault of the code: the `noise` parameter has no effect because each point brings its own noise,
as in the paper; the timer that uses ROS time is not printed anywhere.
