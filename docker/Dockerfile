# ROSpider development container
# ROS 2 Humble + Gazebo Fortress + MoveIt2 + MuJoCo
#
# Isaac Sim is NOT included. It needs its own image (nvcr.io/nvidia/isaac-sim)
# and an RTX GPU. See docs/05-simulation.md.

FROM osrf/ros:humble-desktop-full

ARG USERNAME=dev
ARG UID=1000
ARG GID=1000

ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_DISTRO=humble

# --- system packages -------------------------------------------------------
RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential cmake git curl wget nano vim \
      python3-pip python3-colcon-common-extensions python3-rosdep python3-vcstool \
      ros-humble-moveit \
      ros-humble-ros-gz \
      ros-humble-gz-ros2-control \
      ros-humble-ros2-control \
      ros-humble-ros2-controllers \
      ros-humble-joint-state-publisher-gui \
      ros-humble-xacro \
      ros-humble-nav2-bringup \
      ros-humble-slam-toolbox \
      ros-humble-robot-localization \
      ros-humble-rmw-cyclonedds-cpp \
      ros-humble-tf-transformations \
      ros-humble-apriltag-ros \
      mesa-utils libgl1-mesa-glx libgl1-mesa-dri \
      x11-apps sudo locales \
    && rm -rf /var/lib/apt/lists/*

RUN locale-gen en_US.UTF-8
ENV LANG=en_US.UTF-8

# --- python packages -------------------------------------------------------
RUN pip3 install --no-cache-dir \
      mujoco \
      numpy \
      scipy \
      opencv-python \
      open3d \
      transforms3d \
      pyyaml \
      urdf-parser-py

# --- non-root user ---------------------------------------------------------
RUN groupadd -g ${GID} ${USERNAME} 2>/dev/null || true \
 && useradd -m -u ${UID} -g ${GID} -s /bin/bash ${USERNAME} 2>/dev/null || true \
 && echo "${USERNAME} ALL=(ALL) NOPASSWD:ALL" > /etc/sudoers.d/${USERNAME} \
 && chmod 0440 /etc/sudoers.d/${USERNAME}

USER ${USERNAME}
WORKDIR /home/${USERNAME}/ws

RUN echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc \
 && echo "[ -f /home/${USERNAME}/ws/install/setup.bash ] && source /home/${USERNAME}/ws/install/setup.bash" >> ~/.bashrc \
 && echo "export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp" >> ~/.bashrc \
 && echo "export GZ_SIM_RESOURCE_PATH=/home/${USERNAME}/ws/src:\$GZ_SIM_RESOURCE_PATH" >> ~/.bashrc

CMD ["/bin/bash"]
