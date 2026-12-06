# CLAUDE.md

## What this is
C++ implementation of "Automatic Multi-Sensor Extrinsic Calibration for Mobile Robots"
(Zuniga-Noel et al., RA-L 2019). It calibrates sensors on a planar mobile robot (odometry,
monocular cameras with unknown scale, lasers) from synchronized incremental motions:
- `ground_calib`: z, pitch, roll of a sensor from 3D points on the ground plane (closed form + Ceres).
- `calibrate`: x, y, yaw (and scale for monocular sensors) of every sensor w.r.t. the first one,
  from synchronized planar motions (LO-RANSAC closed form + joint robust Ceres refinement).
  `--scale_ambiguous=n,m` marks scale-ambiguous motion files.
- Variants: `calibrate2`, `calibrate3d`, `closed_form`.
- Simulators: `simulate` (2D), `simulate3d` (odometry + x0.5-scaled camera, full 6-DoF extrinsic),
  `simulate_ground` (camera ground points).
- Tools: `tools/planar` (project 3D trajectories onto the ground plane given pitch/roll),
  `tools/sync` (synchronize trajectories into incremental motions `1.txt`, `2.txt`, ...),
  `tools/trajectory_utils` (`from2dto3d`, `scale_trajectory`).

## Build
Deps: Boost, Ceres (1.13/1.14), Eigen3, gflags, glog. `./build.sh` or
`mkdir build && cd build && cmake .. -DCMAKE_BUILD_TYPE=Release && make -j3`.

## Run
`scripts/simulate.sh <noise>` / `scripts/simulation_experiment.sh <noise>` run the full synthetic
pipeline from the repo root (simulate3d -> simulate_ground -> ground_calib -> planar -> sync ->
calibrate) and print `x y z yaw pitch roll scale`. Ground truth (hard-coded in the simulators):
t = (0.5, 0.1, 1.0) m, R = Rz(-pi/2) Ry(1/12) Rx(-3pi/4), camera scale 0.5 (calibrate reports 2).
Translations come out in the camera's (scaled) units; multiply by the estimated scale for metric.
The README's example section is empty and no real dataset ships with the repo.

## Architecture
- `src/estimators.cpp`, `include/estimators.hpp`: closed-form estimators (Calibration, Ground, 3D).
- `include/refinement.hpp`: Ceres problems (`BatchCalibration`, `GroundCalibration`).
- `include/loransac.h`, `ransac.h`, `random_sampler.*`, `support_measurement.*`: from COLMAP.
- `include/util/`, `include/colmap/`: IO, CSV, args/flags helpers.

## Docker (replication)
- `Dockerfile` (ubuntu:18.04, apt Ceres 1.13), image `osrr/dzunigan__robot_autocalibration:demo`.
- `docker/run_demo.sh [noise levels]` (default 1 2 3, `TRIALS=10`, `CALIB_FLAGS`): runs the upstream
  simulation pipeline per trial, then `docker/evaluate.py` prints median estimates and errors vs
  ground truth and `[demo] RESULT: PASS|FAIL`.
- `docker build -t osrr/dzunigan__robot_autocalibration:demo . && docker run --rm osrr/dzunigan__robot_autocalibration:demo`
- CPU only, ~40 s.

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/dzunigan__robot_autocalibration:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/dzunigan__robot_autocalibration:demo osrr/dzunigan__robot_autocalibration:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
