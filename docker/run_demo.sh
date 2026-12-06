#!/bin/bash
# Synthetic calibration demo, following scripts/simulation_experiment.sh (upstream):
#   simulate3d       -> noisy 3D odometry trajectory + scale-ambiguous (x0.5) camera trajectory
#   simulate_ground  -> noisy ground points seen by the camera (240x320 depth image)
#   ground_calib     -> z, pitch, roll of the camera w.r.t. the ground plane
#   planar           -> project 3D trajectories onto the ground plane
#   sync             -> synchronized incremental planar motions 1.txt, 2.txt
#   calibrate        -> x, y, yaw, scale of the camera w.r.t. odometry (LO-RANSAC + Ceres)
# Usage: run_demo.sh [noise_level ...]   (default: 1 2 3), TRIALS env var (default 10),
#        CALIB_FLAGS env var (default "--scale_ambiguous=2"; upstream script passes none)
set -u
B=/opt/autocalib/build
TRIALS=${TRIALS:-10}
LEVELS=("$@"); [ ${#LEVELS[@]} -eq 0 ] && LEVELS=(1 2 3)
W=$(mktemp -d); cd "$W"
RES=$W/results.txt; : > "$RES"

for n in "${LEVELS[@]}"; do
  # same noise scaling as scripts/simulation_experiment.sh
  lin_std=$(bc <<<"0.001*$n"); ang_std=$(bc <<<"0.03*$n"); point_std=$(bc <<<"0.01*$n")
  echo "[demo] noise level $n: lin_std=$lin_std m, ang_std=$ang_std (x pi rad), point_std=$point_std m"
  for i in $(seq 1 "$TRIALS"); do
    $B/simulate3d --lin_std=$lin_std --ang_std=$ang_std odo.txt cam.txt || exit 1
    $B/simulate_ground --point_std=$point_std points.txt || exit 1
    g=($($B/ground_calib --csv points.txt)) || exit 1
    $B/tools/planar/planar odo.txt odo_planar.txt || exit 1
    $B/tools/planar/planar --pitch=${g[1]} --roll=${g[2]} cam.txt cam_planar.txt || exit 1
    $B/tools/sync/sync odo_planar.txt cam_planar.txt || exit 1
    if ! out=$($B/calibrate ${CALIB_FLAGS---scale_ambiguous=2} 1.txt 2.txt 2>calib.err); then
      echo "  trial $i: calibrate FAILED ($(grep -m1 -o 'Check failed.*' calib.err))"
      echo "$n nan nan nan nan nan nan nan" >> "$RES"; rm -f 1.txt 2.txt odo*.txt cam*.txt points.txt; sleep 1; continue
    fi
    m=($out)
    # x y z yaw pitch roll scale
    line="${m[0]} ${m[1]} ${g[0]} ${m[2]} ${g[1]} ${g[2]} ${m[3]}"
    echo "  trial $i: $line"
    echo "$n $line" >> "$RES"
    rm -f 1.txt 2.txt odo*.txt cam*.txt points.txt
    sleep 1   # simulators seed their PRNG from the clock
  done
done

python3 /opt/autocalib/docker/evaluate.py "$RES"
