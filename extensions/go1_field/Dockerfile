ARG BASE_IMAGE=registry.cookcloud.ru/base_images/ros2-base-humble-arm64:v1.0.1
FROM ${BASE_IMAGE}
USER root
SHELL ["/bin/bash","-o","pipefail","-c"]
RUN . /etc/os-release && test "$VERSION_ID" = 22.04 && apt-get update && apt-get install -y --no-install-recommends \
    build-essential cmake util-linux libeigen3-dev libboost-dev python3-yaml python3-pip python3-colcon-common-extensions \
    ros-humble-ament-cmake-python ros-humble-eigen3-cmake-module ros-humble-tf2-geometry-msgs \
    ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-slam-toolbox ros-humble-rviz2 \
    ros-humble-rmw-cyclonedds-cpp \
    ros-humble-rosidl-default-generators ros-humble-nav2-regulated-pure-pursuit-controller \
    ros-humble-rosbag2 ros-humble-rosbag2-storage-default-plugins && rm -rf /var/lib/apt/lists/*
RUN python3 -m pip install --no-cache-dir "https://github.com/Urika000/free-dog-unitree-safety/releases/download/v0.1.0-beta.3/free_dog_unitree_safety-0.1.0b3-cp310-cp310-linux_$(uname -m).whl" \
    && python3 -c 'from ucl.highCmd import highCmd; from ucl.enums import MotorModeHigh, GaitType; from ucl.unitreeConnection import unitreeConnection; highCmd().buildCmd()'
WORKDIR /opt/field
COPY src/ src/
RUN source /opt/ros/humble/setup.bash && colcon build --merge-install --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
COPY field /usr/local/bin/field
COPY record_attempt /usr/local/bin/record_attempt
COPY cyclonedds/ /opt/cyclonedds/
RUN chmod +x /usr/local/bin/field /usr/local/bin/record_attempt
ENV ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ENTRYPOINT ["/usr/local/bin/field"]
CMD ["sleep","infinity"]
