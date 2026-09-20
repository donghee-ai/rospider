# ROSpider development container
# ROS 2 Jazzy (Ubuntu 24.04) + Gazebo Harmonic + MoveIt2 + MuJoCo
#
# Isaac Sim is NOT included. It needs its own image (nvcr.io/nvidia/isaac-sim)
# and an RTX GPU. See docs/05-simulation.md.

FROM osrf/ros:jazzy-desktop-full

ARG USERNAME=dev
ARG UID=1000
ARG GID=1000

ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_DISTRO=jazzy

# --- system packages -------------------------------------------------------
RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential cmake git curl wget nano vim \
      python3-pip python3-colcon-common-extensions python3-rosdep python3-vcstool \
      ros-jazzy-moveit \
      ros-jazzy-ros-gz \
      ros-jazzy-gz-ros2-control \
      ros-jazzy-ros2-control \
      ros-jazzy-ros2-controllers \
      ros-jazzy-joint-state-publisher-gui \
      ros-jazzy-xacro \
      ros-jazzy-nav2-bringup \
      ros-jazzy-slam-toolbox \
      ros-jazzy-robot-localization \
      ros-jazzy-rmw-cyclonedds-cpp \
      ros-jazzy-tf-transformations \
      ros-jazzy-apriltag-ros \
      ros-jazzy-trac-ik-kinematics-plugin \
      python3-numpy python3-scipy python3-opencv python3-yaml \
      mesa-utils libgl1 libglx-mesa0 libgl1-mesa-dri \
      x11-apps sudo locales \
    && rm -rf /var/lib/apt/lists/*

RUN locale-gen en_US.UTF-8
ENV LANG=en_US.UTF-8

# --- python packages -------------------------------------------------------
# numpy / scipy / opencv / yaml은 위에서 apt로 넣었다. 24.04는 PEP 668이 걸려 있어
# pip이 데비안 패키지를 덮어쓰려다 실패한다 (RECORD 파일이 없다).
# 같은 이유로 open3d는 뺐다. psutil 충돌로 빌드가 깨진다. 필요해지면 그때 넣는다.
RUN pip3 install --no-cache-dir --break-system-packages \
      mujoco \
      transforms3d \
      urdf-parser-py

# --- shell 환경 -------------------------------------------------------------
# Ubuntu 기본 .bashrc는 비대화형 셸에서 즉시 return한다. 거기에만 source를 넣으면
# `bash -lc "..."`(run.sh build-ws, docker compose exec)에서 ros2를 못 찾는다.
# 로그인 셸이 읽는 profile.d에도 같은 내용을 둔다.
RUN printf '%s\n' \
      'source /opt/ros/jazzy/setup.bash' \
      '[ -f /home/dev/ws/install/setup.bash ] && source /home/dev/ws/install/setup.bash' \
      'export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp' \
      'export GZ_SIM_RESOURCE_PATH=/home/dev/ws/src:$GZ_SIM_RESOURCE_PATH' \
      > /etc/profile.d/10-rospider.sh

# --- non-root user ---------------------------------------------------------
# Ubuntu 24.04 베이스 이미지에는 이미 UID 1000(ubuntu) 사용자가 있다.
# 그대로 useradd 하면 실패하므로 먼저 비켜 준다.
RUN if id -u ${UID} >/dev/null 2>&1; then userdel -r "$(id -un ${UID})" 2>/dev/null || true; fi \
 && groupadd -g ${GID} ${USERNAME} 2>/dev/null || true \
 && useradd -m -u ${UID} -g ${GID} -s /bin/bash ${USERNAME} \
 && echo "${USERNAME} ALL=(ALL) NOPASSWD:ALL" > /etc/sudoers.d/${USERNAME} \
 && chmod 0440 /etc/sudoers.d/${USERNAME}

USER ${USERNAME}
WORKDIR /home/${USERNAME}/ws

RUN echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc \
 && echo "[ -f /home/${USERNAME}/ws/install/setup.bash ] && source /home/${USERNAME}/ws/install/setup.bash" >> ~/.bashrc \
 && echo "export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp" >> ~/.bashrc \
 && echo "export GZ_SIM_RESOURCE_PATH=/home/${USERNAME}/ws/src:\$GZ_SIM_RESOURCE_PATH" >> ~/.bashrc

CMD ["/bin/bash"]
