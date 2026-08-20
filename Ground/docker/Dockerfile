FROM osrf/ros:melodic-desktop-full

SHELL ["/bin/bash", "-c"]

RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
    build-essential \
    git \
    python-catkin-tools \
    python-rosdep \
    python-rosinstall \
    python-vcstool \
    ros-melodic-controller-manager \
    ros-melodic-effort-controllers \
    ros-melodic-gazebo-ros-control \
    ros-melodic-joint-state-controller \
    ros-melodic-joint-trajectory-controller \
    ros-melodic-moveit \
    ros-melodic-navigation \
    ros-melodic-position-controllers \
    ros-melodic-robot-state-publisher \
    ros-melodic-ros-controllers \
    ros-melodic-rqt-controller-manager \
    ros-melodic-transmission-interface \
    ros-melodic-xacro \
    && rm -rf /var/lib/apt/lists/*

RUN echo 'source /opt/ros/melodic/setup.bash' >> /root/.bashrc
WORKDIR /ws
