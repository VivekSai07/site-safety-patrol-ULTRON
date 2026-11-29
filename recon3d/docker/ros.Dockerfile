# ROS 2 Humble backends for benchmarking (FAST-LIO2 fork, MOLA-LO, RTAB-Map). Not built/validated on the laptop yet.
FROM ros:humble-ros-base-jammy
RUN apt-get update && apt-get install -y --no-install-recommends ros-humble-rtabmap-ros ros-humble-mola ros-humble-mola-lidar-odometry \
    ros-humble-pcl-ros ros-humble-pcl-conversions ros-humble-rosbag2-storage-mcap libeigen3-dev libpcl-dev python3-colcon-common-extensions && rm -rf /var/lib/apt/lists/*
COPY third_party /ws/src
WORKDIR /ws
RUN . /opt/ros/humble/setup.sh && colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release || true
