---
venue: IROS
year: 2024
repo: davidea97__MEMROC
url: https://github.com/davidea97/MEMROC
commit: 2a6ed2f
paper: "MEMROC: Multi-Eye to Mobile RObot Calibration"
languages: C++
ros: none
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/run_demo.sh, docker/make_synthetic.py, docker/evaluate.py
base_image: ubuntu:22.04
gpu_required: "no"
data: synthetic (generated in the container in the MEMROC layout with ground truth; the authors' Google Drive dataset requires an access request)
demo: generates a 3-camera, 100-pose synthetic sequence (5x4 checkerboard, 10 cm squares, ground point clouds), runs MEMROC + Joint-MEMROC and an OpenCV hand-eye baseline, scores per-axis errors against ground truth
run_command: docker build --progress=plain -t osrr/davidea97__memroc:demo . && docker run --rm --cpus=3 --name osrr_memroc osrr/davidea97__memroc:demo
result: partial
result_detail: "own synthetic data, 100 poses: Joint-MEMROC camera-to-robot error t=1.09/0.46/0.02 cm, r=0.26/0.23/0.32 deg (paper Table I 0.66/0.16/0.14 cm, 0.14/0.14/0.15 deg); with odometry noise lambda=5 tx error rises to 5 cm (paper claims < 2 cm); authors' dataset not accessible, RobotAutocalib/SensorX2Car not run"
fixes: VTK include dir added for PCL 1.12 on Ubuntu 22.04; Ceres num_threads 20 -> $MEMROC_THREADS (default 3) in the image copy; synthetic data generator and evaluator written because the dataset is access-restricted and the program prints no errors
image_size: 2.9 GB
build_minutes: 5
work_minutes: 40
date: "2026-12-06"
---

## Summary

MEMROC calibrates several cameras with respect to a mobile robot base from planar robot motion
(odometry) plus checkerboard PnP poses (AX = XB, Ceres), and fixes the unobservable camera height with a
RANSAC ground-plane fit of each camera's point cloud; Joint-MEMROC adds camera-to-camera constraints.
The code builds cleanly on Ubuntu 22.04 (one include-path fix). The authors' dataset on Google Drive is
**not publicly accessible** (the folder answers with a Google sign-in page / HTTP 401; GitHub issue #3
"the dataset is not available and need permission for access" — the author replies "Just ask for the
permission"), so the paper's numbers could not be reproduced on the paper's data. Instead the demo
generates a synthetic dataset that mirrors the paper's synthetic setup (3 front-facing cameras, 5x4
checkerboard with 10 cm squares, 100 poses, odometry noise model of Sec. V-A) with known ground truth,
runs the unmodified MEMROC algorithm and scores it with the paper's metric. On noise-free odometry the
errors are of the paper's order (about 1 cm / 0.3 deg; z almost exact thanks to the ground plane),
and they shrink with the number of images as in Fig. 4. Under odometry noise the forward (tx) error
grows to 2-7 cm, more than the paper's "< 2 cm up to lambda=10" claim (Fig. 5) on our trajectories.

## Repository

- C++17 / CMake, single executable `MEMROC <data_folder>`; deps Ceres, OpenCV, Eigen, PCL, yaml-cpp.
- Input layout: `CalibrationInfo.yaml`, `cameraN/{image,pose,clouds}/NNNN.*`, `intrinsic_pars_file.yaml`.
- Output: printed 4x4 camera-to-robot matrices (`Best H2e MEMROC:` / `Best H2e MEMROC joint:`), no
  error computation (a `readGt` helper exists in utils.cpp but is never called).
- No Dockerfile, no tests, no sample data in the repo. No neural networks.

## Steps

1. Read README, CMakeLists, `Calibrator.cpp`, `MobileHandEyeCalibrator.cpp`, cost functors in
   `include/handeye_calibrator.h`: X = camera pose in the base frame, base origin on the floor
   (residual `X.z - |plane d|`). Ceres `num_threads = 20` hard-coded.
2. Dataset: `gdown --folder` on the README link -> `401 ... You may need to change the permission to
   'Anyone with the link'`; plain fetch of the folder URL returns a "Google Drive: Sign-in" page; GitHub
   issue #3 confirms access must be requested. Per the rules (no sign-up/login for data) it was not used.
3. Paper (arXiv 2410.08805) read for the synthetic setup and metrics: Husky with 3 cameras, 5x4
   checkerboard with 10 cm squares, 100 poses per run, per-axis tx/ty/tz [cm] and roll/pitch/yaw [deg]
   errors (Tables I/II), image-count study (Fig. 4), odometry noise sigma_t = lambda*0.2 cm,
   sigma_r = lambda*0.01 rad, lambda in [0,10] (Fig. 5). Baselines: RobotAutocalib (Zuñiga-Noël et al.),
   SensorX2Car (Yan et al., learning-based), Li stereo calibration.
4. `Dockerfile` (Ubuntu 22.04, apt Ceres 2.0.0 / OpenCV 4.5.4 / PCL 1.12 / Eigen 3.4 / yaml-cpp).
   First build failed:
   `/usr/include/pcl-1.12/pcl/visualization/point_cloud_geometry_handlers.h:49:10: fatal error: vtkSmartPointer.h: No such file or directory`
   (upstream includes `pcl_visualizer.h`, PCL_INCLUDE_DIRS lacks VTK). Fix: `-DCMAKE_CXX_FLAGS="-I/usr/include/vtk-9.1"`.
   Ceres threads patched with sed in the image copy to `$MEMROC_THREADS` (default 3). Build 57 s
   (apt layer ~4 min), image 2.9 GB.
5. `docker/make_synthetic.py`: renders 1280x720 images (README intrinsics) of a vertical, 10 deg tilted
   5x4 board 3 m ahead by homography warping on a random texture background (+blur, noise sigma 2),
   cameras at (0.35,±0.20,0.55)/(0.40,0,0.65) m, yaw ±8/0 deg, pitch 6-8 deg down, roll ±1.5 deg;
   robot poses x in [-1.2,0.8] m, y in ±0.6 m, yaw ±20 deg with the board visible in all three cameras;
   per-pose ground + board point clouds (4000 pts, 2 mm noise) in the camera frame; odometry relative
   to the first pose with optional Gaussian noise per pose on x, y, yaw. First version put the board out
   of the side cameras' view (pose sampler never terminated); board lowered and camera yaws reduced.
6. `docker/evaluate.py` parses the printed matrices and computes per-axis errors (camera-to-robot averaged
   over cameras; camera-to-camera averaged over the 3 pairs); `--baseline` runs OpenCV `calibrateHandEye`
   (Tsai, Park, Daniilidis) on the same detections/odometry as a classical hand-eye baseline.
7. `docker/run_demo.sh`: clean (lambda=0) and lambda=5 runs with 100 poses; PASS if the clean run is
   < 2 cm / < 1 deg on every axis for both MEMROC variants. `run_demo.sh sweep`: images {10,25,50,100}
   x lambda {0,5,10} x 3 seeds.
8. Ran the default demo twice (identical output) and the sweep (36 runs, 7.4 min, load average 11-13
   then ~7-10 on the shared host; container capped with `--cpus=3`). Each MEMROC run on 3x100 images
   takes 7-10 s (load average ~9-14).

## Result

Default demo (100 poses per camera, all 300 images detected), load average 7-9:

```
[demo] clean: MEMROC exit=0, 7.1 s; Camera 1: process completed, 100 filtered images;...
[eval] camera-to-robot mean abs error over cameras
[eval] method              tx[cm]   ty[cm]   tz[cm]  rx[deg]  ry[deg]  rz[deg]
[eval] MEMROC                1.25     0.47     0.02     0.27     0.24     0.31
[eval] Joint-MEMROC          1.09     0.46     0.02     0.26     0.23     0.32
[eval] OpenCV-Tsai         216.26    23.36    58.33    46.97    80.08    53.12
[eval] OpenCV-Park            nan      nan      nan      nan      nan      nan
[eval] OpenCV-Daniilidis    12.67    17.43  2555.55     0.60     0.60     0.95
[eval] camera-to-camera mean abs error over camera pairs
[eval] MEMROC                1.11     0.40     2.42     0.06     0.42     0.40
[eval] Joint-MEMROC          1.05     0.36     2.14     0.06     0.40     0.44
...
[eval] camera-to-robot (noisy_l5)
[eval] MEMROC                5.06     1.53     0.01     0.39     0.60     0.25
[eval] Joint-MEMROC          5.04     0.54     0.01     0.38     0.60     0.28
[eval] camera-to-camera (noisy_l5)
[eval] MEMROC                2.70     0.28     2.02     0.07     0.28     0.27
[eval] Joint-MEMROC          0.39     0.33     1.92     0.05     0.36     0.36
[demo] clean     Joint-MEMROC  c2r max axis error: t=1.09 cm, r=0.32 deg -> < 2 cm / 1 deg
[demo] noisy_l5  Joint-MEMROC  c2r max axis error: t=5.04 cm, r=0.60 deg -> above 2 cm / 1 deg (informative only)
[demo] RESULT: PASS (criterion: noise-free run, MEMROC and Joint-MEMROC camera-to-robot error < 2 cm and < 1 deg on every axis)
```

Comparison with the paper (synthetic, camera-to-robot, Table I; ours = one 100-pose clean run on our own synthetic data):

| | tx | ty | tz [cm] | rx | ry | rz [deg] |
|---|---|---|---|---|---|---|
| paper MEMROC | 0.61 | 0.25 | 0.15 | 0.08 | 0.13 | 0.16 |
| paper Joint-MEMROC | 0.66 | 0.16 | 0.14 | 0.14 | 0.14 | 0.15 |
| ours MEMROC | 1.25 | 0.47 | 0.02 | 0.27 | 0.24 | 0.31 |
| ours Joint-MEMROC | 1.09 | 0.46 | 0.02 | 0.26 | 0.23 | 0.32 |

Camera-to-camera (Table II, paper Joint-MEMROC 0.20/0.25/0.78 cm, 0.22/0.23/0.14 deg): ours
1.05/0.36/2.14 cm, 0.06/0.40/0.44 deg.

Sweep (mean over the 6 per-axis errors split into translation [cm] / rotation [deg], 3 seeds each):

```
[sweep] lambda=0  images/cam=10  Joint-MEMROC: t=2.12 r=0.83  MEMROC: t=2.20 r=0.80
[sweep] lambda=0  images/cam=25  Joint-MEMROC: t=1.66 r=0.81  MEMROC: t=1.58 r=0.81
[sweep] lambda=0  images/cam=50  Joint-MEMROC: t=1.01 r=0.48  MEMROC: t=0.97 r=0.48
[sweep] lambda=0  images/cam=100 Joint-MEMROC: t=0.74 r=0.34  MEMROC: t=0.68 r=0.34
[sweep] lambda=5  images/cam=10  Joint-MEMROC: t=5.48 r=1.11  MEMROC: t=5.50 r=1.05
[sweep] lambda=5  images/cam=25  Joint-MEMROC: t=2.91 r=0.81  MEMROC: t=2.86 r=0.81
[sweep] lambda=5  images/cam=50  Joint-MEMROC: t=2.82 r=0.71  MEMROC: t=3.03 r=0.71
[sweep] lambda=5  images/cam=100 Joint-MEMROC: t=2.31 r=0.45  MEMROC: t=2.75 r=0.44
[sweep] lambda=10 images/cam=10  Joint-MEMROC: t=5.69 r=1.47  MEMROC: t=6.05 r=1.44
[sweep] lambda=10 images/cam=25  Joint-MEMROC: t=5.70 r=1.08  MEMROC: t=6.08 r=1.07
[sweep] lambda=10 images/cam=50  Joint-MEMROC: t=6.22 r=0.99  MEMROC: t=7.01 r=0.99
[sweep] lambda=10 images/cam=100 Joint-MEMROC: t=5.47 r=0.60  MEMROC: t=6.73 r=0.61
```

Observations: (a) with clean odometry the error falls steadily with the number of images (about 2 cm /
0.8 deg at 10 images, 0.7 cm / 0.34 deg at 100), the trend of Fig. 4, with absolute values roughly 2x the
paper's; (b) tz is almost exact (0.01-0.02 cm) thanks to the ground-plane constraint, while the classic
OpenCV hand-eye solvers are degenerate under planar motion (Park returns NaN; Tsai/Daniilidis give
decimetre-to-metre errors, z unconstrained), which is the limitation MEMROC addresses; (c) under odometry
noise our tx (forward) error reaches 2-7 cm, above the paper's < 2 cm claim; rotation stays < 1 deg for
>= 50 images; Joint-MEMROC helps camera-to-camera accuracy most (tx 2.70 -> 0.39 cm at lambda=5) and
camera-to-robot only slightly.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/davidea97__MEMROC.git
cd davidea97__MEMROC
docker build --progress=plain -t osrr/davidea97__memroc:demo .
docker run --rm --cpus=3 --name osrr_memroc osrr/davidea97__memroc:demo                 # ~1 min, prints [demo] RESULT
docker run --rm --cpus=3 --name osrr_memroc osrr/davidea97__memroc:demo \
    /opt/memroc/docker/run_demo.sh sweep                                                # ~8 min, image-count x noise sweep
# with the authors' dataset (after obtaining access) or own data in the MEMROC layout:
docker run --rm --cpus=3 -v <data>:/data osrr/davidea97__memroc:demo /opt/memroc/build/MEMROC /data/<sequence>/
```

## Limitations / notes

- The authors' synthetic + real dataset (Google Drive) requires an access request / Google sign-in, so
  Tables I-III were not reproduced on the paper's data; all numbers above come from our own synthetic
  generator, whose geometry, trajectories and noise model are guesses at the paper's Gazebo setup
  (e.g. our odometry noise is added independently to every absolute pose; the exact model in the paper
  is not specified). Differences to the paper (factor ~2 in clean errors, larger noisy tx errors) may
  come from these choices (yaw range ±20 deg, board 3 m away) rather than from the code.
- Real-data experiments (Table III, Fig. 6) not run: no accessible real data.
- Baselines: RobotAutocalib (Zuñiga-Noël et al.) and SensorX2Car (Yan et al., learning-based, OpenCalib)
  and the Li stereo calibration were not run (separate code bases with their own data formats; not
  set up within the time box). OpenCV's classic hand-eye solvers were run instead as a simple
  motion-based reference.
- CPU only, headless; Ceres limited to 3 threads; deterministic output (two runs identical).
- Point-cloud plane normals from PCL have arbitrary sign; MEMROC keeps a height only when normal.z >
  0.995, so on some waypoints the z constraint is dropped (upstream behaviour, unchanged).
