# ROSpider 개발 컨테이너 — 실기체와 같은 환경
# Ubuntu 22.04 + ROS 2 Humble + Gazebo Fortress
#
# **실기체와 공식 위키가 22.04 + Humble이다.** 교육자료가 실기체 화면을 따라가야 하므로
# 개발 환경도 같은 배포판으로 맞춘다. Isaac Sim은 별도 이미지(Dockerfile.isaac, 5.1).
#
# 24.04/Jazzy 판(Dockerfile.jazzy)은 지웠다 (2026-10, 개발을 Humble로 확정). 그 환경의
# 결과는 docs/2-우리가한것/실험-0001·0002에 있고 파일은 git 이력에 있다.

FROM osrf/ros:humble-desktop-full

ARG USERNAME=dev
ARG UID=1000
ARG GID=1000

ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_DISTRO=humble

# --- 시스템 패키지 ----------------------------------------------------------
# Humble은 Gazebo Fortress(ignition)와 짝이다. Jazzy의 Harmonic과 플러그인 이름이 다르다.
RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential cmake git curl wget nano vim \
      python3-pip python3-colcon-common-extensions python3-rosdep python3-vcstool \
      ros-humble-moveit \
      ros-humble-ros-gz \
      ros-humble-ign-ros2-control \
      ros-humble-ros2-control \
      ros-humble-ros2-controllers \
      ros-humble-topic-based-ros2-control \
      ros-humble-joint-state-publisher-gui \
      ros-humble-xacro \
      ros-humble-nav2-bringup \
      ros-humble-slam-toolbox \
      ros-humble-cartographer-ros \
      ros-humble-robot-localization \
      ros-humble-imu-filter-madgwick \
      ros-humble-laser-filters \
      ros-humble-rmw-cyclonedds-cpp \
      ros-humble-tf-transformations \
      ros-humble-apriltag-ros \
      python3-numpy python3-scipy python3-opencv python3-yaml \
      mesa-utils libgl1-mesa-glx libgl1-mesa-dri \
      x11-apps sudo locales \
    && rm -rf /var/lib/apt/lists/*

RUN locale-gen en_US.UTF-8
ENV LANG=en_US.UTF-8

# --- 파이썬 패키지 ----------------------------------------------------------
# 22.04는 PEP 668이 없어 --break-system-packages가 필요 없다 (24.04와 다른 점).
# fast-simplification: 충돌 메시 삼각형 줄이기 (tools/make_sim_urdf.py)
RUN pip3 install --no-cache-dir \
      fast-simplification==0.2.0 \
      mujoco \
      transforms3d \
      urdf-parser-py

# --- 셸 환경 ----------------------------------------------------------------
# 기본 .bashrc는 비대화형 셸에서 즉시 return한다. `bash -lc`에서도 ros2를 찾도록
# profile.d에 같은 내용을 둔다.
RUN printf '%s\n' \
      'source /opt/ros/humble/setup.bash' \
      '[ -f /home/dev/ws/install/setup.bash ] && source /home/dev/ws/install/setup.bash' \
      'export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp' \
      'export IGN_GAZEBO_RESOURCE_PATH=/home/dev/ws/src:$IGN_GAZEBO_RESOURCE_PATH' \
      'export GZ_SIM_RESOURCE_PATH=/home/dev/ws/src:$GZ_SIM_RESOURCE_PATH' \
      > /etc/profile.d/10-rospider.sh

# --- 사용자 ----------------------------------------------------------------
# 22.04 베이스에는 UID 1000이 비어 있다 (24.04는 ubuntu가 차지하고 있어 지워야 했다).
RUN if id -u ${UID} >/dev/null 2>&1; then userdel -r "$(id -un ${UID})" 2>/dev/null || true; fi \
 && groupadd -g ${GID} ${USERNAME} 2>/dev/null || true \
 && useradd -m -u ${UID} -g ${GID} -s /bin/bash ${USERNAME} \
 && echo "${USERNAME} ALL=(ALL) NOPASSWD:ALL" > /etc/sudoers.d/${USERNAME} \
 && chmod 0440 /etc/sudoers.d/${USERNAME}

USER ${USERNAME}
WORKDIR /home/${USERNAME}/ws

# RobosEasy 팀 표준 alias (cw·cb·cbs·sb·rt …). 대화형 셸에서만 쓰인다
COPY --chown=${USERNAME} roboseasy_bashrc.sh /home/${USERNAME}/.roboseasy_bashrc.sh

RUN echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc \
 && echo "[ -f /home/${USERNAME}/ws/install/setup.bash ] && source /home/${USERNAME}/ws/install/setup.bash" >> ~/.bashrc \
 && echo "export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp" >> ~/.bashrc \
 && echo "export IGN_GAZEBO_RESOURCE_PATH=/home/${USERNAME}/ws/src:\$IGN_GAZEBO_RESOURCE_PATH" >> ~/.bashrc \
 && echo "source ~/.roboseasy_bashrc.sh" >> ~/.bashrc

CMD ["/bin/bash"]
