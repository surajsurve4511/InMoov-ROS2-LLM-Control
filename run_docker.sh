#!/bin/bash

# Build the docker image
echo "Building ROS 2 Docker image..."
docker build -t inmoov_ros2 .

# Allow local X11 connections for GUI (RViz/Gazebo)
xhost +local:root

# Run the container, mounting the src directory
echo "Starting ROS 2 container..."
docker run -it --rm \
  --name inmoov_ros2_container \
  --net=host \
  --device=/dev/dri:/dev/dri \
  --env="DISPLAY" \
  --env="QT_X11_NO_MITSHM=1" \
  --volume="/tmp/.X11-unix:/tmp/.X11-unix:rw" \
  --volume="$(pwd)/src:/inmoov_ws/src:rw" \
  inmoov_ros2 bash
