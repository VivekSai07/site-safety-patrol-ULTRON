# ULTRON robot image: everything that runs next to the B2's own drivers (camera, lidar, IMU), in one container.
# ROS 2 Humble (dashboard bridge, relay, lidar odometry, pointcloud_to_laserscan, slam_toolbox, Nav2, explore_lite)
# plus the pipeline's Python (YOLOE on the GPU, the OpenAI vision model over HTTPS). The repo itself is mounted at
# /ultron at run time (docker-deploy/compose.yaml), so `git pull` updates the code without a rebuild; this image
# holds only what the code needs. Build and run: scripts/robot.sh build / up. Details: docs/ROBOT_CONTAINER.md.
#
# BASE: any Ubuntu 22.04 image with ROS 2 Humble installed from apt at /opt/ros/humble.
#   x86 (testing on a workstation): ros:humble-ros-base (default)
#   Jetson (the B2's Orin):  TODO(jetson) an L4T image matching the robot's JetPack (`cat /etc/nv_tegra_release`
#       on the robot). JetPack 6.x (L4T r36, Ubuntu 22.04) is needed for Humble from apt. Candidates:
#       - dustynv/ros:humble-ros-base-l4t-r36.<x>.0 (jetson-containers; ROS built from source in /opt/ros/humble:
#         the apt installs below then need `ros-humble-*` replaced by source builds, so prefer the next one)
#       - nvcr.io/nvidia/l4t-jetpack:r36.<x>.0 (CUDA, cuDNN, TensorRT) + the ROS apt repository, as below.
ARG BASE=ros:humble-ros-base
FROM ${BASE}

SHELL ["/bin/bash", "-c"]
ENV DEBIAN_FRONTEND=noninteractive

# ROS: the ROS apt repository if the base has none (an L4T image), then the stack.
RUN if ! ls /etc/apt/sources.list.d/ | grep -q ros; then \
        apt-get update && apt-get install -y --no-install-recommends curl ca-certificates gnupg lsb-release && \
        curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg && \
        echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(lsb_release -cs) main" \
            > /etc/apt/sources.list.d/ros2.list; \
    fi && \
    apt-get update && apt-get install -y --no-install-recommends \
        ros-humble-ros-base ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-slam-toolbox ros-humble-pointcloud-to-laserscan \
        ros-humble-rmw-cyclonedds-cpp ros-humble-rmw-fastrtps-cpp ros-humble-tf2-ros-py ros-humble-tf2-tools \
        ros-humble-rosbag2-storage-default-plugins ros-humble-sensor-msgs-py \
        python3-pip python3-venv python3-colcon-common-extensions build-essential git curl procps tmux \
        libgl1 libglib2.0-0 \
    && rm -rf /var/lib/apt/lists/*

# explore_lite (frontier exploration), from source at the commit the Isaac demo-room run used.
ARG EXPLORE_COMMIT=326cf8a0b487c34246bb8f3326afbcd69576dc60
RUN mkdir -p /opt/explore_ws/src && cd /opt/explore_ws/src && \
    git clone https://github.com/robo-friends/m-explore-ros2.git && cd m-explore-ros2 && git checkout ${EXPLORE_COMMIT} && \
    source /opt/ros/humble/setup.bash && cd /opt/explore_ws && \
    colcon build --packages-select explore_lite_msgs explore_lite --cmake-args -DCMAKE_BUILD_TYPE=Release && \
    rm -rf build log && chmod -R a+rX /opt/explore_ws

# Python for the pipeline: a venv that also sees the system's ROS packages (rclpy for the relay and the bridge).
RUN python3 -m venv --system-site-packages /venv && /venv/bin/pip install --no-cache-dir -U "pip>=23" wheel
# PyTorch, per architecture.
#   x86: the CUDA wheels below (TORCH_INDEX).
#   Jetson: TODO(jetson) NVIDIA's wheels for the robot's JetPack, not PyPI's (those are CPU-only on aarch64):
#     - https://pypi.jetson-ai-lab.dev/jp6/cu126 (jetson-containers' index): --build-arg TORCH_INDEX=<that URL>
#     - or the wheel from NVIDIA's "PyTorch for Jetson" page (developer.nvidia.com), copied in and installed here
#   or a base image that already has torch: --build-arg TORCH_INDEX=none skips this step.
ARG TORCH_INDEX=https://download.pytorch.org/whl/cu128
ARG TORCH_PACKAGES="torch torchvision"
# Jetson torch (jetson-ai-lab jp6/cu126, torch 2.11) links libcudss.so.0 and libopenblas.so.0, which JetPack's
# L4T image lacks (read from the wheel's libtorch_cuda.so / libtorch_cpu.so with readelf, 2026-11-29).
# cuDSS from NVIDIA's redist for Jetson (linux-aarch64, CUDA 12), checksum-pinned. arm64 only: x86 torch bundles it.
ARG CUDSS_ARCHIVE=libcudss-linux-aarch64-0.7.1.4_cuda12-archive
ARG CUDSS_SHA256=f283c31b6badf4a5277014295705eac8e6e28f27de30d746719ea1cef7a750b8
RUN if [ "$(dpkg --print-architecture)" = arm64 ] && [ "${TORCH_INDEX}" != none ]; then \
        apt-get update && apt-get install -y --no-install-recommends libopenblas0 libgomp1 xz-utils curl ca-certificates && \
        rm -rf /var/lib/apt/lists/* && \
        curl -fsSL -o /tmp/cudss.tar.xz \
            https://developer.download.nvidia.com/compute/cudss/redist/libcudss/linux-aarch64/${CUDSS_ARCHIVE}.tar.xz && \
        echo "${CUDSS_SHA256}  /tmp/cudss.tar.xz" | sha256sum -c && \
        mkdir -p /opt/cudss && tar -xJf /tmp/cudss.tar.xz -C /opt/cudss --strip-components=1 && rm /tmp/cudss.tar.xz && \
        echo /opt/cudss/lib > /etc/ld.so.conf.d/cudss.conf && ldconfig; fi
RUN if [ "${TORCH_INDEX}" != none ]; then \
        /venv/bin/pip install --no-cache-dir ${TORCH_PACKAGES} --index-url ${TORCH_INDEX}; fi
# The pipeline's own packages (pyproject.toml extras), from a copy of pyproject.toml: the code comes from the mount.
COPY pyproject.toml /tmp/ultron/pyproject.toml
RUN mkdir -p /tmp/ultron/src/ultron && touch /tmp/ultron/src/ultron/__init__.py && \
    /venv/bin/pip install --no-cache-dir "/tmp/ultron[protocol,dashboard,bags,detector]" opencv-python-headless scipy && \
    /venv/bin/pip uninstall -y ultron-site-safety-patrol && rm -rf /tmp/ultron && \
    echo /ultron/src > $(/venv/bin/python -c 'import site; print(site.getsitepackages()[0])')/ultron.pth
# The mounted repo's code is importable through the .pth above: no PYTHONPATH anywhere.

# Unitree: unitree_ros2 messages (/opt/unitree_ros2), unitree_sdk2 C++ (/opt/unitree_robotics), unitree_sdk2py
# in /venv with CycloneDDS C 0.10.2 (/opt/cyclonedds). Commits are pinned in the script; override with build args.
ENV CYCLONEDDS_HOME=/opt/cyclonedds
COPY docker-deploy/install_unitree.sh /tmp/install_unitree.sh
RUN bash /tmp/install_unitree.sh /venv/bin/pip && rm /tmp/install_unitree.sh

# Detector weights (YOLOE and the text encoder its prompts need), so the robot needs no download at start.
RUN mkdir -p /opt/ultron/models && cd /opt/ultron/models && \
    /venv/bin/python -c "from ultralytics import YOLOE; m = YOLOE('yoloe-11l-seg.pt'); m.set_classes(['ladder'], m.get_text_pe(['ladder']))" \
    && ls -la /opt/ultron/models && chmod -R a+rX /opt/ultron

ENV PATH=/venv/bin:$PATH HOME=/tmp PYTHONUNBUFFERED=1

# The build fails here, not on the robot, if anything the stack imports is missing. No GPU is needed: this checks
# that every library loads and that torch is a CUDA build (PyPI's aarch64 torch is CPU-only).
COPY docker-deploy/check_image.sh /check_image.sh
RUN bash /check_image.sh

COPY docker-deploy/entrypoint.sh /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]
CMD ["manual"]
