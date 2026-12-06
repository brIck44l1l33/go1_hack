# Ноутбук (amd64): RViz2 задания 2 + запись rosbag. Сборка из папки go1_field:
#   docker build -f viewer/Dockerfile -t go1-viewer:amd64 .
ARG BASE_IMAGE=registry.cookcloud.ru/base_images/ros2-base-humble-amd64:v1.0.1
FROM ${BASE_IMAGE}
USER root
SHELL ["/bin/bash","-o","pipefail","-c"]
RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential cmake python3-colcon-common-extensions python3-yaml \
    ros-humble-rviz2 ros-humble-rviz-default-plugins ros-humble-nav2-rviz-plugins ros-humble-nav2-msgs \
    ros-humble-image-transport ros-humble-compressed-image-transport ros-humble-rqt-image-view \
    ros-humble-rosbag2 ros-humble-rosbag2-storage-default-plugins ros-humble-ros2bag \
    ros-humble-rmw-cyclonedds-cpp ros-humble-rosidl-default-generators \
    && rm -rf /var/lib/apt/lists/*
WORKDIR /opt/viewer
COPY src/go1_interfaces src/go1_interfaces
RUN source /opt/ros/humble/setup.bash && colcon build --merge-install --cmake-args -DBUILD_TESTING=OFF
COPY src/go1_field_navigation/rviz/ /opt/viewer/rviz/
COPY record_attempt /usr/local/bin/record_attempt
COPY cyclonedds/ /opt/cyclonedds/
COPY viewer/entrypoint.sh /usr/local/bin/viewer
RUN chmod +x /usr/local/bin/record_attempt /usr/local/bin/viewer
ENV ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ENTRYPOINT ["/usr/local/bin/viewer"]
CMD ["rviz2", "-d", "/opt/viewer/rviz/task2.rviz"]
