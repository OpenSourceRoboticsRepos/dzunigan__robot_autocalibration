# robot_autocalibration (Zuniga-Noel et al., RA-L 2019) -- automatic multi-sensor extrinsic
# calibration from synchronized planar motions + ground-plane observations. CPU-only, no ROS.
#
# Build:   docker build --progress=plain -t osrr/dzunigan__robot_autocalibration:demo .
#
# Run the synthetic demo (paper's own simulation pipeline: odometry + scale-ambiguous monocular
# camera mounted with a full 6-DoF extrinsic, ground plane points; 10 trials per noise level),
# prints estimated extrinsics, errors vs ground truth and "[demo] RESULT: PASS|FAIL":
#          docker run --rm --name osrr_autocalib osrr/dzunigan__robot_autocalibration:demo
#          docker run --rm --name osrr_autocalib osrr/dzunigan__robot_autocalibration:demo \
#              /opt/autocalib/docker/run_demo.sh 1 2 4      # custom noise levels
#
# Other entry points (binaries in /opt/autocalib/build):
#          calibrate [--scale_ambiguous=2] motions1.txt motions2.txt ...   -> x y yaw scale per sensor
#          ground_calib --csv points.txt                                   -> z pitch roll
#          tools/planar/planar, tools/sync/sync, simulate3d, simulate_ground
#
# Ubuntu 18.04 gives Ceres 1.13 / Eigen 3.3.4 / Boost 1.65, close to the versions in the README
# (Ceres 1.14, Ubuntu 16.04-era toolchain).
FROM ubuntu:18.04

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake libboost-filesystem-dev libboost-system-dev libboost-math-dev \
        libceres-dev libeigen3-dev libgflags-dev libgoogle-glog-dev libsuitesparse-dev \
        bc python3 python3-numpy \
    && rm -rf /var/lib/apt/lists/*

COPY . /opt/autocalib
WORKDIR /opt/autocalib
RUN mkdir -p build && cd build \
    && cmake .. -DCMAKE_BUILD_TYPE=Release \
    && make -j3

CMD ["/opt/autocalib/docker/run_demo.sh"]
