# I2EKF-LO (IROS 2024) on ROS Noetic, headless demo on complete sequences of the paper.
#
#   docker build -t i2ekf-lo:demo .
#   python3 docker/fetch_data.py <data>          # 0.7 GB: corridor, from the Google Drive folder of the README
#   docker run --rm --user "$(id -u):$(id -g)" -v <data>:/data:ro -v <out>:/out i2ekf-lo:demo
#                                                # about 3 minutes (bag at real time)
#
# Options (-e):
#   SEQUENCES="corridor parking hall"  HIT-TIB (Table II); eee_01 ... rtp_03: NTU VIRAL (Table I).
#              Download them first: docker/fetch_data.py <data> parking hall eee_03
#   MODE=paper     adaptive process noise on (Eq. 19), Livox scans split in 6 (issue #3)
#   MODE=released  the files of config/ as they are, only with the topic of NTU VIRAL
#   MODE=wo_i2     as paper, with one undistortion per frame ("w/o i2" in the paper)
#   RATE=1         playback speed;  EXTRA="mapping: {max_iteration: 30}"  any other parameter
# No GPU is needed. <out>/<mode>/<sequence>/ gets the trajectory (TUM format), the parameters and the node's log.
FROM ros:noetic-perception-focal

SHELL ["/bin/bash", "-o", "pipefail", "-c"]
ENV DEBIAN_FRONTEND=noninteractive

# The ROS source of the base image (snapshots.ros.org) answers 403: use packages.ros.org with the current key.
RUN rm -f /etc/apt/sources.list.d/ros1-snapshots.list \
 && apt-get update \
 && apt-get install -y --no-install-recommends ca-certificates curl \
 && curl -fsSL --retry 5 https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
      -o /usr/share/keyrings/ros-archive-keyring.gpg \
 && echo "deb [signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros/ubuntu focal main" \
      > /etc/apt/sources.list.d/ros1-latest.list \
 && apt-get update \
 && apt-get install -y --no-install-recommends git libapr1-dev libceres-dev python3-dev python3-pip \
 && rm -rf /var/lib/apt/lists/*

RUN pip3 install --no-cache-dir evo==1.28.0

# livox_ros_driver needs the Livox-SDK library.
RUN git clone --depth 1 --branch v2.3.0 https://github.com/Livox-SDK/Livox-SDK.git /opt/Livox-SDK \
 && cmake -S /opt/Livox-SDK -B /opt/Livox-SDK/build -DCMAKE_BUILD_TYPE=Release \
 && make -C /opt/Livox-SDK/build -j2 install \
 && rm -rf /opt/Livox-SDK \
 && git clone --depth 1 --branch v2.6.0 https://github.com/Livox-SDK/livox_ros_driver.git \
      /catkin_ws/src/livox_ros_driver

COPY . /catkin_ws/src/i2ekf_lo
# The messages first: CMakeLists.txt does not make the node wait for the ones of livox_ros_driver.
RUN source /opt/ros/noetic/setup.bash \
 && cd /catkin_ws \
 && catkin_make -j2 -DBUILD_SOPHUS_TESTS=OFF -DBUILD_SOPHUS_EXAMPLES=OFF livox_ros_driver_generate_messages_cpp \
 && catkin_make -j2 i2ekf_lo_mapping \
 && rm -rf build \
 && useradd --create-home demo

ENV DATA_DIR=/data OUT_DIR=/out HOME=/home/demo
RUN mkdir -p /out && chmod 777 /out /home/demo
USER demo
CMD ["bash", "/catkin_ws/src/i2ekf_lo/docker/run_demo.sh"]
