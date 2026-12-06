# VI-RPE (RA-L 2018) replication image - ROS 1 Melodic, CPU only.
#
# Build:
#   docker build --progress=plain -t osrr/v4rl-ucy__vi_rpe:demo .
# Run the headless synthetic demo (LED-constellation images + IMU with ground truth ->
# pf_mpe (LED detection + P3P + particle filter) -> vi_rpe (REF mode) -> ethzasl_msf pose_sensor):
#   docker run --rm --name osrr_virpe -e ROS_DOMAIN_ID=257 osrr/v4rl-ucy__vi_rpe:demo
# Prints per-stage errors and "[demo] RESULT: PASS|FAIL".
# Options (env): DEMO_DURATION (s, default 60), ROS_MASTER_PORT (default 11300+ROS_DOMAIN_ID).
FROM ros:melodic-perception-bionic

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      git python-catkin-tools python-numpy python-opencv python-yaml \
      libgoogle-glog-dev libgflags-dev libeigen3-dev libyaml-cpp-dev \
      ros-melodic-mav-msgs ros-melodic-tf-conversions ros-melodic-eigen-conversions \
      ros-melodic-cmake-modules ros-melodic-image-transport ros-melodic-cv-bridge \
      ros-melodic-dynamic-reconfigure ros-melodic-nodelet ros-melodic-tf \
      ros-melodic-image-geometry ros-melodic-compressed-image-transport \
    && rm -rf /var/lib/apt/lists/*

# Third-party dependencies listed in the README, pinned to the commits used for this replication.
WORKDIR /ws/src
RUN set -e; \
    clone() { git clone -q https://github.com/$1 $(basename $1) && git -C $(basename $1) checkout -q $2; }; \
    clone catkin/catkin_simple 0e62848b12da76c8cc58a1add42b4f894d1ac21e; \
    clone ethz-asl/eigen_catkin 3323b388540fa95ec9da6f9cd887f70ead055edb; \
    clone ethz-asl/glog_catkin 40a9edadd15c59f8b57dc947d0135b0a007ea10b; \
    clone ethz-asl/gflags_catkin fc38fc525f7d48881aebb27a7b9978453556bbd4; \
    clone ethz-asl/eigen_checks 22a6247a3df11bc285d43d1a030f4e874a413997; \
    clone ethz-asl/minkindr 564f12639a8447d4d3e5e7707851424302941056; \
    clone ethz-asl/minkindr_ros 5528b042124fe056a7cf53f96c8b39e1e32ec2b9; \
    clone ethz-asl/ethzasl_msf 3da58233ac264ebbaa5f5bc0301c48d6be16942b; \
    clone VIS4ROB-lab/pf_monocular_pose_estimator 5b1508c65afa651e1a4cbe642fed5dd7367f29dc; \
    touch minkindr/minkindr_python/CATKIN_IGNORE ethzasl_msf/msf_eval/CATKIN_IGNORE ethzasl_msf/ethzasl_msf/CATKIN_IGNORE

COPY . /ws/src/vi_rpe
WORKDIR /ws
RUN . /opt/ros/melodic/setup.sh && catkin config --extend /opt/ros/melodic \
      --cmake-args -DCMAKE_BUILD_TYPE=Release \
    && catkin build -j3 -p1 --no-status --summarize

ENV ROS_DOMAIN_ID=257
CMD ["bash", "/ws/src/vi_rpe/docker/run_demo.sh"]
