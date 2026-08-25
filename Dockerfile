FROM osrf/ros:humble-desktop-full

# Set environment variables to avoid user interaction during installation
ENV DEBIAN_FRONTEND=noninteractive

# Force apt to use IPv4 and switch to a faster mirror to prevent hanging
RUN mkdir -p /etc/apt/apt.conf.d && echo 'Acquire::ForceIPv4 "true";' > /etc/apt/apt.conf.d/99force-ipv4 && \
    sed -i 's/archive.ubuntu.com/mirrors.kernel.org/g' /etc/apt/sources.list && \
    sed -i 's/security.ubuntu.com/mirrors.kernel.org/g' /etc/apt/sources.list

# Install required dependencies for building and running InMoov in ROS 2
RUN apt-get update && apt-get install -y \
    python3-pip \
    python3-colcon-common-extensions \
    python3-rosdep \
    ros-humble-joint-state-publisher-gui \
    ros-humble-ros-gz \
    ros-humble-ign-ros2-control \
    ros-humble-ros2-control \
    ros-humble-ros2-controllers \
    ros-humble-rqt-joint-trajectory-controller \
    ros-humble-moveit \
    ros-humble-xacro \
    git \
    nano \
    sudo \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /inmoov_ws

# Setup bashrc
RUN echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
RUN echo "if [ -f /inmoov_ws/install/setup.bash ]; then source /inmoov_ws/install/setup.bash; fi" >> ~/.bashrc

CMD ["bash"]
