---
venue: RAL
year: 2019
repo: dzunigan__robot_autocalibration
url: https://github.com/dzunigan/robot_autocalibration
commit: 1f30b14
paper: Automatic Multi-Sensor Extrinsic Calibration For Mobile Robots
languages: C++
ros: none
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/run_demo.sh, docker/evaluate.py
base_image: ubuntu:18.04
gpu_required: "no"
data: synthetic (upstream simulators simulate3d + simulate_ground)
demo: paper's synthetic experiment (odometry + scale-ambiguous monocular camera, 6-DoF extrinsic + scale), 10 trials x noise levels 1,2,3; errors vs ground truth
run_command: docker build --progress=plain -t osrr/dzunigan__robot_autocalibration:demo . && docker run --rm --name osrr_autocalib osrr/dzunigan__robot_autocalibration:demo
result: partial
result_detail: "synthetic, noise 1 (10/10 trials): median t_err 0.99 cm, R_err 0.25 deg, scale err 0.3 % (x=49.2 cm, scale 1.99 = paper Table I); noise 2/3 median t_err 4.3/9.2 cm, with 1-2/10 mirrored ground-plane solutions (reviewer: partial because the paper's real-robot datasets are not released; only the synthetic experiment, which matches Table I, was reproduced)"
fixes: none needed in code; built with apt Ceres 1.13 on Ubuntu 18.04; demo wraps upstream simulation_experiment.sh with --scale_ambiguous=2, failure handling and GT evaluation
image_size: 581 MB
build_minutes: 2
work_minutes: 30
date: "2026-12-06"
---

## Summary
The repository builds out of the box on Ubuntu 18.04 (Ceres 1.13, Eigen 3.3.4, Boost 1.65). No real
dataset is bundled or linked (README "Example" section is empty), so the demo runs the paper's own
synthetic experiment pipeline (`scripts/simulation_experiment.sh`): `simulate3d` -> `simulate_ground`
-> `ground_calib` -> `planar` -> `sync` -> `calibrate`, 10 trials per noise level, and compares the
calibrated camera extrinsics (x, y, z, yaw, pitch, roll, scale) with the simulator's ground truth.
Results at noise level 1 match the paper's Table I closely.

## Repository
- C++11 / CMake, deps Boost, Ceres, Eigen, gflags, glog. No ROS, no GPU, no neural networks.
- Executables: `calibrate` (planar x, y, yaw, scale via LO-RANSAC + Ceres), `ground_calib` (z, pitch,
  roll from ground points), `calibrate2`, `calibrate3d`, `closed_form`, simulators `simulate`,
  `simulate3d`, `simulate_ground`, tools `planar`, `sync`, `from2dto3d`, `scale_trajectory`.
- Ground truth in simulators: t = (0.5, 0.1, 1.0) m, R = Rz(-pi/2) Ry(1/12) Rx(-3pi/4)
  (yaw -90 deg, pitch 4.77 deg, roll -135 deg), camera translations scaled by 0.5 (scale 2).

## Steps
1. Read README, CMakeLists, `scripts/*.sh`, simulators. README lists no dataset; the paper's real
   data (Blanco et al. parking dataset, authors' Giraff robot sequences) are not provided in the repo
   in the required synchronized-motion format, so the synthetic pipeline is used (as the brief allows).
2. Dockerfile on ubuntu:18.04 with apt `libceres-dev` etc.; `make -j3`. Built first try (~2 min).
3. First demo run: one trial aborted with
   `F... calibrate.cpp:200] Check failed: models.size() == 1 (0 vs. 1)` (closed-form estimator
   returned no model on the RANSAC inliers). Added per-trial failure handling (counted, stored as NaN).
4. Found output convention empirically: `calibrate` x, y and `ground_calib` z are in the camera's
   scaled units (0.246, 0.049, 0.500), scale ~2 maps to metric. `evaluate.py` converts with the
   estimated scale before computing errors.
5. Used `--scale_ambiguous=2` (the upstream script omits it; checked that omitting it gives the same
   level-1 median result, 5 trials: t_err 1.12 cm, R_err 0.11 deg).
6. Simulators seed the PRNG from the clock, so the script sleeps 1 s between trials; results vary
   run to run.

## Result
```
[demo] ground truth: x=0.500 y=0.100 z=1.000 yaw=-1.5708 pitch=0.0833 roll=-2.3562 scale=0.500
[demo] scale convention: estimated scale compared with 2.000
noise     ok fail | median estimate  x y z [m]  yaw pitch roll [rad]  scale        | t_err cm R_err deg  s_err %
    1     10    0 |   0.246   0.049   0.500  -1.574   0.083  -2.356   1.994 |     0.99     0.25     0.30   (median; mean 1.12 / 0.26 / 0.36)
    2     10    0 |   0.235   0.046   0.500  -1.572   0.083  -2.355   1.969 |     4.25     0.22     1.57   (median; mean 22.85 / 18.35 / 2.00)
    3     10    0 |   0.216   0.042   0.499  -1.571   0.083  -2.355   1.936 |     9.20     0.99     3.18   (median; mean 45.70 / 36.72 / 3.89)
[demo] PASS criterion: lowest noise level >= 80 % trials succeed and median errors < 5 cm, < 2 deg, < 5 % scale
[demo] RESULT: PASS
```
Comparison with paper Table I (simulation, averages; paper values from the arXiv HTML via a summary,
not re-verified verbatim):

| noise | quantity | paper | ours (median, metric = est x scale) |
|---|---|---|---|
| 1 | x, y, z [cm] | 49.2, 9.8, 99.5 | 49.1, 9.8, 99.7 |
| 1 | yaw, pitch, roll [deg] | -89.8, 4.77, -135 | -90.2, 4.77, -135.0 |
| 1 | scale | 1.99 | 1.994 |
| 2 | x, y, z [cm] | 46.8, 9.4, 98.4 | 46.3, 9.1, 98.5 |
| 2 | yaw [deg] / scale | -90.27 / 1.97 | -90.1 / 1.969 |

Mean errors at noise 2/3 are inflated by 1 resp. 2 trials (of 10) where the ground-plane estimate
picks the mirrored solution (z = -0.5, pitch -0.083, roll +0.786, yaw +1.09) - a sign ambiguity
of the ground normal; medians are unaffected. In an earlier run one of 4 trials at noise 1 aborted
on the closed-form check above.

## How to reproduce
```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/dzunigan__robot_autocalibration.git
cd dzunigan__robot_autocalibration
docker build --progress=plain -t osrr/dzunigan__robot_autocalibration:demo .
docker run --rm --name osrr_autocalib osrr/dzunigan__robot_autocalibration:demo
# options: noise levels as args, TRIALS=N, CALIB_FLAGS="" (upstream script behaviour)
docker run --rm --name osrr_autocalib -e TRIALS=20 osrr/dzunigan__robot_autocalibration:demo /opt/autocalib/docker/run_demo.sh 1 2
```
Build log and demo output: /data/ecervera/replication_scratch/dzunigan__robot_autocalibration/{build.log,demo.log}.

## Limitations / notes

- **Reviewer note (result changed from success to partial):** the synthetic experiment reproduces the paper's Table I, but the real-data experiments (parking dataset, Giraff robot sequences) cannot be run because the data are not provided.
- Only the synthetic experiment is reproduced; the real-data experiments (outdoor parking dataset of
  Blanco et al., indoor Giraff robot with camera + Hokuyo laser + ORB-SLAM) need preprocessed
  trajectories that are not distributed with the repo.
- Simulation trials are not deterministic (clock-seeded PRNG); occasional mirrored ground-plane
  solutions and rare `calibrate` aborts (`models.size() == 1`) were observed, both handled/counted.
- The paper's noise description (rotation lambda x 0.03 rad) differs from the code, which multiplies
  the 0.03 x lambda sample by pi; we used the upstream script's values.
- CPU-only; whole demo ~40 s. Upstream files untouched.
