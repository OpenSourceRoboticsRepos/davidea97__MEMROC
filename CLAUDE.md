# CLAUDE.md

## What this is

MEMROC (Multi-Eye to Mobile RObot Calibration, Allegro, Terreran, Ghidoni, IROS 2024): motion-based
extrinsic calibration of several cameras with respect to a mobile robot base. Each camera observes a
static checkerboard while the robot moves on the floor; the hand-eye problem AX = XB (A = relative
odometry, B = relative PnP camera motion) is solved per camera with Ceres, and the z-translation that
planar motion leaves unobservable is fixed with the camera height obtained from a RANSAC ground-plane
fit of each camera's point cloud. "Joint-MEMROC" adds camera-to-camera constraints for cameras that see
the pattern at the same waypoint.

## Build

C++17, CMake. Dependencies: Ceres, OpenCV >= 4.2, Eigen 3, PCL, yaml-cpp.

```
mkdir build && cd build && cmake .. && make -j3
```

On Ubuntu 22.04 (PCL 1.12) add `-DCMAKE_CXX_FLAGS="-I/usr/include/vtk-9.1"` (PCL visualization headers
are included but the VTK include dir is not exported).

## Run

```
./build/MEMROC <data_folder>/
```

`<data_folder>` holds `CalibrationInfo.yaml` (number_of_cameras, camera_folder_prefix, number_of_rows /
number_of_columns = inner corners, size [m], resize_factor) and `camera1..N/` with `image/NNNN.png`,
`pose/NNNN.csv` (4x4 odometry pose relative to the first pose, comma or space separated),
`clouds/NNNN.txt` (x y z per line, camera frame) and `intrinsic_pars_file.yaml`. Output is printed only:
`Best H2e MEMROC: <i>[4x4]` and `Best H2e MEMROC joint: <i>[4x4]` = camera pose in the robot base frame
(base origin on the floor). No error metrics are computed by the program.

## Architecture

- `src/main.cpp` -> `Calibrator::calibration()` (`src/Calibrator.cpp`): read data (`Reader`), checkerboard
  detection + PnP RANSAC (`Detector`, `utils.cpp: filterRansac`), relative poses, SVD alignment of
  robot/camera trajectories (rough camera rotation), ground plane per waypoint (PCL SAC plane; height kept
  only if normal . z > 0.995), then `MobileHandEyeCalibrator::mobileCalibration` /
  `mobileJointCalibration` (Ceres LM, numeric-diff cost functors in `include/handeye_calibrator.h`).
- Ceres `num_threads` is hard-coded to 20 upstream (the Docker image patches it to `$MEMROC_THREADS`, default 3).

## Docker (replication)

- `Dockerfile`: Ubuntu 22.04 + apt Ceres 2.0 / OpenCV 4.5 / PCL 1.12; builds `/opt/memroc/build/MEMROC`.
- `docker/make_synthetic.py`: synthetic dataset generator in the MEMROC layout with ground truth
  (`GT/gt_camN.csv`): 3 front-facing cameras, 5x4 checkerboard with 10 cm squares, N planar poses,
  ground point clouds, optional odometry noise (paper: sigma_t = lambda*0.2 cm, sigma_r = lambda*0.01 rad).
- `docker/evaluate.py`: per-axis camera-to-robot and camera-to-camera errors (paper Tables I/II metric);
  `--baseline` also runs OpenCV `calibrateHandEye` (Tsai/Park/Daniilidis) on the same detections.
- `docker/run_demo.sh` (default CMD): clean + lambda=5 runs, prints `[demo] RESULT: PASS|FAIL`;
  `run_demo.sh sweep`: image count x noise sweep.

```
docker build --progress=plain -t osrr/davidea97__memroc:demo .
docker run --rm --cpus=3 --name osrr_memroc osrr/davidea97__memroc:demo
```

The authors' Google Drive dataset requires an access request, so it is not used.
