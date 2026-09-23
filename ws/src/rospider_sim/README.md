---
id: pkg-sim
title: rospider_sim
type: package
status: active
updated: 2026-09-21
tags: [simulation, mujoco, gazebo, isaac-sim, teleop]
related: [index-packages, guide-simulation-ko, guide-simulation-en, doc-simulation]
---

# rospider_sim

공식 URDF를 시뮬레이터에 올리기 위한 **우리 쪽 자산**. 공식 저장소
(`ws/hiwonder_rospider/`)는 고치지 않고, 필요한 것을 여기서 덧붙인다.

세 시뮬레이터(MuJoCo·Gazebo·Isaac Sim) 모두 같은 URDF에서 관절 29개를 낸다.

절차는 [2-우리가한것/실행방법/ko/SIMULATION.md](../../../2-우리가한것/실행방법/ko/SIMULATION.md)에 있다.

## 왜 필요한가

공식 `rospider_description`에는 `<gazebo>` 태그도, 센서도, 다리 18축용 `ros2_control`도 없다.
MuJoCo는 메시 경로의 `file://` 접두를 읽지 못하고, URDF에는 액추에이터가 없다.
그 간극을 메우는 것이 이 패키지다.

## 구성

| 경로 | 무엇 | 상태 |
| --- | --- | --- |
| `tools/make_mjcf.py` | URDF → MJCF 변환. freejoint·액추에이터·mimic equality·바닥을 넣는다 | 동작 확인 |
| `tools/mj_check.py` | MJCF 최소 점검. 서 있는 자세로 2초 돌려 주저앉거나 발산하지 않는지 본다 | 통과 |
| `tools/mj_view.py` | MuJoCo 뷰어. 서 있는 로봇을 눈으로 본다 | 동작 확인 |
| `config/mujoco.yaml` | 타임스텝, 중력, 액추에이터 게인, 서 있는 자세, 접촉 파라미터 | 조절값 |
| `urdf/rospider_gazebo.urdf.xacro` | Gazebo 래퍼. ros2_control 24축, 센서 3종, gz_ros2_control | 동작 확인 |
| `worlds/rospider_empty.sdf` | 빈 월드 + 바닥 + 벽. Imu·Sensors 시스템 플러그인과 GUI 시점 포함 | 동작 확인 |
| `launch/gazebo.launch.py` | Gazebo 실행, 스폰, 브리지, 컨트롤러 | 동작 확인 |
| `config/ros2_controllers.yaml` | leg(18) / arm(5) / gripper(1) / joint_state_broadcaster | 동작 확인 |
| `config/gz_bridge.yaml` | gz→ROS 토픽 연결. 카메라는 lazy | 동작 확인 |
| `tools/gz_check.py` | Gazebo 토픽 수신량 점검 | 통과 |
| `tools/stop_sim.sh` | 남은 시뮬 프로세스 정리 | 동작 확인 |
| `tools/make_usd.py` | URDF → USD (Isaac Sim 6.1). `file://` 제거, 고정 조인트 유지 | 동작 확인 |
| `tools/isaac_check.py` | Isaac 최소 점검. Physics 변형 선택, 관절 수·기립 높이 | 통과 |
| `config/isaac.yaml` | Physics 변형, 드라이브 게인, 물리 dt | 조절값 |
| `rospider_sim/gait_node.py` | 삼각보행. `/cmd_vel` → `/leg_controller/joint_trajectory` | 동작 확인 |
| `tools/ik_server.py` | 공식 `kinematics.so`(aarch64)를 ARM64 컨테이너에서 TCP로 빌려 줌 | 동작 확인 |
| `tools/calibrate_signs.py` | 공식 IK 각도 ↔ URDF 관절 부호 맞춤 (MuJoCo 정기구학) | 동작 확인 |
| `config/gait.yaml` | 보행 주기, 보폭, 상한, 기본 자세 | 조절값 |
| `config/ekf.yaml` | 상태 추정. 공식 ekf.yaml 값 그대로 | 동작 확인 |
| `launch/localization.launch.py` | rf2o + EKF (+RViz). `/odom`과 TF를 낸다 | 동작 확인 |
| `rviz/sim.rviz` | 로봇·TF·라이다·오도메트리·지도·카메라 | 동작 확인 |
| `config/slam.yaml` | slam_toolbox. 공식 slam.yaml 값 그대로 | 동작 확인 |
| `config/lidar_filters.yaml` | 라이다 필터. 공식 값 + 드라이버가 하던 각도 크롭 | 동작 확인 |
| `tools/make_sim_urdf.py` | 충돌 형상을 발끝 구로 단순화. **이게 없으면 시뮬이 사실상 멈춘다** | 동작 확인 |
| `rospider_sim/arm_ik.py` | 팔 5축 역기구학 (URDF 기준 해석해). 시뮬 실측 오차 4.5 mm | 동작 확인 |
| `rospider_sim/arm_pick_node.py` | 집어 옮기기 동작. IK·그리퍼 명령 | 동작(파지 미완) |
| `tools/calibrate_arm.py` | 공식 팔 IK 부호를 실측으로 맞춰 보는 도구 | 동작 확인 |
| `worlds/rospider_room.sdf` | 8×8 m 방 + 기둥 + 작업대 + 젠가 블록 3개 | 동작 확인 |
| `launch/slam.launch.py` | slam_toolbox (lifecycle 전이 포함). `/map` 발행 | 동작 확인 |
| `rospider_sim/teleop_wasd_node.py` | WASD 키보드 조종. `/cmd_vel` 발행 | 동작 확인 |
| `tools/isaac_teleop.py` | Isaac Sim에 관절 명령을 넣는 다리. Gazebo의 `gz_ros2_control` 자리 | 동작 확인 |
| `tools/mj_teleop.py` | MuJoCo에 관절 명령을 넣는 다리. 실시간 계수 1.00 | 동작 확인 |
| `tools/isaac_sim.sh` | Isaac·IK 컨테이너를 한 번에 띄우고 WASD까지 연결 | 동작 확인 |

## 인터페이스

아직 노드가 없다. Gazebo 단계에서 채운다.

Gazebo에서 띄웠을 때 실기체와 같은 이름으로 나온다.

| 방향 | 이름 | 타입 |
| --- | --- | --- |
| 발행 | `/joint_states` | `sensor_msgs/JointState` |
| 발행 | `/scan` | `sensor_msgs/LaserScan` |
| 발행 | `/imu` | `sensor_msgs/Imu` |
| 발행 | `/depth_cam/rgb/image_raw` | `sensor_msgs/Image` (lazy) |
| 발행 | `/depth_cam/depth/points` | `sensor_msgs/PointCloud2` (lazy) |
| 액션 | `leg_controller/follow_joint_trajectory` | `control_msgs/FollowJointTrajectory` |
| 액션 | `arm_controller/follow_joint_trajectory` | `control_msgs/FollowJointTrajectory` |
| 액션 | `gripper_controller/follow_joint_trajectory` | `control_msgs/FollowJointTrajectory` |
| 구독 | `/cmd_vel` | `geometry_msgs/Twist` (보행 노드) |

## 파라미터

`config/mujoco.yaml` 하나다. **좌표·게인·임계값은 코드에 하드코딩하지 않는다**
(규칙.md 5절).

| 이름 | 기본값 | 설명 |
| --- | --- | --- |
| `mujoco.timestep` | 0.002 | s. 접촉이 튀면 줄인다 |
| `mujoco.actuator.leg.kp` | 20.0 | 다리 위치 게인. 주저앉으면 올린다 |
| `mujoco.actuator.arm.kp` | 15.0 | 팔 위치 게인 |
| `mujoco.stance.femur` | -0.9 | rad. 서 있는 자세. 격자 탐색으로 찾았다 |
| `mujoco.stance.tibia` | 0.7 | rad. 같은 방법 |
| `mujoco.contact.floor_friction` | [1.0, 0.005, 0.0001] | 바닥 마찰 |

## 실행

```bash
# 컨테이너 안, /home/dev/ws
xacro src/rospider_description/urdf/rospider.xacro > /tmp/rospider.urdf
python3 src/rospider_sim/tools/make_mjcf.py --urdf /tmp/rospider.urdf --out /tmp/rospider.mjcf
python3 src/rospider_sim/tools/mj_check.py /tmp/rospider.mjcf
MUJOCO_GL=glx python3 src/rospider_sim/tools/mj_view.py /tmp/rospider.mjcf

# Gazebo
ros2 launch rospider_sim gazebo.launch.py
python3 src/rospider_sim/tools/gz_check.py 12
bash src/rospider_sim/tools/stop_sim.sh

# Isaac Sim (rospider-isaac:jazzy 이미지, 호스트에서 docker run)
/opt/isaac-venv/bin/python src/rospider_sim/tools/make_usd.py \
    --urdf build/sim/rospider.urdf --out build/sim/rospider.usd
/opt/isaac-venv/bin/python src/rospider_sim/tools/isaac_check.py build/sim/rospider.usd
```

## 상위

[../README.md](../README.md)
