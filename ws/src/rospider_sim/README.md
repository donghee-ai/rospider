---
id: pkg-sim
title: rospider_sim
type: package
status: active
updated: 2026-10-06
tags: [simulation, mujoco, gazebo, isaac-sim, teleop]
related: [index-packages, guide-simulation-ko, guide-simulation-en, doc-simulation, exp-0015, pkg-manipulation, pkg-perception, pkg-task, doc-urdf-changes]
---

# rospider_sim

공식 URDF를 시뮬레이터(Gazebo·MuJoCo·Isaac Sim)에 올리는 **시뮬 전용 패키지**:
URDF 래퍼·월드·launch·센서 브리지, 보행 노드, 시뮬 전용 노드와 점검 도구.
공식 저장소(`ws/hiwonder_rospider/`)는 고치지 않고 여기서 덧붙인다.
팔은 [`rospider_manipulation`](../rospider_manipulation/README.md), 블록 찾기는
[`rospider_perception`](../rospider_perception/README.md), 작업(젠가)은 [`rospider_task`](../rospider_task/README.md).
절차는 [COMMANDS.md](../../../docs/2-우리가한것/실행방법/ko/COMMANDS.md).

## 노드

| 실행파일 | 하는 일 |
| --- | --- |
| `gait_node` | 삼각보행. `/cmd_vel` → 다리 18축 궤적. IK는 공식 `kinematics.so`(ARM64 IK 서버) |
| `teleop_wasd_node` | WASD 키보드 → `/cmd_vel` |
| `imu_lowpass_node` | 시뮬 전용. gz IMU 250 Hz를 5개씩 평균해 `/imu_corrected` 50 Hz (실기체 IMU 칩처럼). 멈춰 있을 때 자이로 편향을 축마다 잡아 뺀다 (실기체 `imu_calib` 자리) |

### gait_node

- 구독: `/cmd_vel` (geometry_msgs/Twist)
- 발행: `/leg_controller/joint_trajectory` (trajectory_msgs/JointTrajectory)
- 파라미터: [`config/gait.yaml`](config/gait.yaml)

| 이름 | 기본값 | 뜻 |
| --- | --- | --- |
| `ik_host`, `ik_port` | `127.0.0.1`, 5599 | IK 서버 |
| `rate_hz` | 50.0 | 제어 주기 |
| `cycle_seconds` | 1.6 | 한 걸음 주기 [s] |
| `step_length_mm_per_mps` | 700.0 | 속도 1 m/s → 보폭 [mm] |
| `step_height_mm` | 25.0 | 스윙 다리를 드는 높이 |
| `max_step_mm` | 65.0 (yaml) | 보폭 상한 (공식 범위 0~65 mm) |
| `turn_gain` | 1.0 | 회전 세기 배율 |
| `stance_feet_mm` | 공식 `DEFAULT_POSE` | 기본 자세 발끝 [mm]. 서 있을 때 바꾸면 다리를 하나씩 옮긴다 |
| `crouch_mm` | 0.0 | 몸통을 낮추는 양 [mm] |
| `stance_step_seconds` | 1.0 | 자세 바꿀 때 다리 하나에 걸리는 시간 [s] |
| `odom_scale_x`, `odom_scale_y` | 0.76, 0.58 | 다리 오도메트리(`/odom_gait`) 미끄러짐 배율 — 시뮬 실측, 실기체는 다시 잰다 |

자세 바꾸기 (예: 젠가 작업 자세 — 앞다리를 옆·뒤로 벌려 몸 앞을 비운다):

```bash
ros2 param set /gait_node stance_feet_mm "[100.0, 200.0, -70.0, 0.0, 183.535, -70.0, -163.6, 140.805, -70.0, -163.6, -140.805, -70.0, 0.0, -183.535, -70.0, 100.0, -200.0, -70.0]"
```

### teleop_wasd_node

- 발행: `/cmd_vel` (geometry_msgs/Twist)
- 파라미터: `linear_speed` 0.2 m/s, `angular_speed` 0.5 rad/s

## 런치

| 파일 | 올리는 것 |
| --- | --- |
| `gazebo.launch.py` | Gazebo(Fortress) + 로봇 스폰 + 센서·파지 브리지 + 컨트롤러 4개 |
| `localization.launch.py` | 라이다 필터 → rf2o + IMU 필터 → EKF → `/odom` (실기체와 같은 체인. 기본 `ekf_legged.yaml`은 rf2o 입력을 끈다) |
| `slam.launch.py` | slam_toolbox → `/map` |
| `navigation.launch.py` | Nav2 (Rotation Shim + RPP, 지도 `maps/room.yaml`) |

Gazebo·MuJoCo·Isaac 모두 실기체와 같은 토픽을 낸다:
`/clock`, `/joint_states`, `/scan_raw` (LaserScan 450빔), `/imu_corrected` (Imu 50 Hz),
Gazebo만 `/depth_cam/rgb/image_raw`·`/depth_cam/depth/points`.
`localization.launch.py`가 여기서 `/scan`, `/imu`, `/odom`을 만든다.

## 도구 (`tools/`, ROS 노드 아님)

| 파일 | 무엇 |
| --- | --- |
| `rospider_sim/sim_truth.py` (모듈) | 시뮬 참값 읽기 `robot_state()`·`model_poses()` — 채점·비교·참값 판에만 |
| `make_sim_urdf.py` | 충돌 메시 삼각형 줄이기(작은 메시는 원본) + 팔·그리퍼 관절 한계를 실기체 서보 값으로 (Gazebo) |
| `terrain_lanes.py` | 험지 시험장에 넣을 계단 오르내리기·울퉁불퉁한 바닥 줄의 SDF를 낸다 (`rospider_terrain.sdf` 끝에 붙인다, 실험-0014) |
| `gripper_geometry.py` | 그리퍼 명령값별 손가락 표면 간격·손끝 깊이 (URDF 순기구학) |
| `terrain_test.py` | 험지 시험장(`worlds/rospider_terrain.sdf`) 줄마다 걷기 판정 (몸이 장애물 위에 있는 구간 최고 높이) |
| `odom_check.py` | 상태 추정(/odom)을 참값과 비교: 제자리 회전·직진·옆걸음 |
| `map_check.py` | 저장한 지도를 월드 참값(정적 상자)과 비교: 유령 칸 비율·거리 분포·면 덮음 |
| `ik_server.py` | 공식 `kinematics.so`(aarch64)를 ARM64 컨테이너에서 TCP로 |
| `make_mjcf.py` · `mj_check.py` · `mj_view.py` · `mj_teleop.py` | MuJoCo: 변환·점검·뷰어·ROS 연결 |
| `make_usd.py` · `isaac_check.py` · `isaac_teleop.py` · `isaac_sim.sh` | Isaac Sim 5.1: 변환·점검·ROS 연결·실행 |
| `gz_check.py` | Gazebo 토픽 수신량 점검 + 카메라 영상이 한 색(빈 장면)인지 |
| `calibrate_signs.py` · `calibrate_arm.py` | 공식 IK ↔ URDF 부호 맞춤 |
| `stop_sim.sh` | 남은 시뮬 프로세스 정리 |

## 설정

| 파일 | 무엇 |
| --- | --- |
| `config/gait.yaml` | 보행 (`gait_node`) |
| `config/gait_rough.yaml` | 험지 보행 (gait.yaml 뒤에 겹쳐 씀): 발 들기 45 mm, 주기 2.4 s |
| `config/ros2_controllers.yaml` | leg(18) / arm(5) / gripper(6) / joint_state_broadcaster |
| `config/lidar_filters.yaml`, `ekf.yaml`, `slam.yaml`, `nav2.yaml` | 공식 설정 (시뮬 조정은 파일 안에 표시) |
| `config/ekf_legged.yaml`, `slam_legged.yaml` | 공식 설정 위에 겹쳐 쓰는 다리 로봇용 값 (기본으로 켜짐). EKF: 전진·옆은 다리 오도메트리, 회전은 자이로만 (rf2o 끔). SLAM: 회전 중 스캔 받기 |
| `config/nav2_legged.yaml` | Nav2 다리 로봇용 (기본). 목표 허용오차 사슬, 회전·가속 한계, 몸 반경 |
| `config/mujoco.yaml`, `isaac.yaml` | 시뮬 도구용 (ROS 파라미터 파일 아님) |

## 실행

```bash
# 컨테이너 안, /home/dev/ws
colcon build --symlink-install --packages-select rospider_sim && source install/setup.bash

ros2 launch rospider_sim gazebo.launch.py \
  world:=install/rospider_sim/share/rospider_sim/worlds/rospider_room.sdf
ros2 run rospider_sim gait_node --ros-args --params-file src/rospider_sim/config/gait.yaml
ros2 run rospider_sim teleop_wasd_node
```

보행에는 IK 서버가 필요하다 — 호스트에서 `./ws/src/rospider_sim/tools/isaac_sim.sh start`가
같이 띄운다. 시뮬레이터별 전체 명령은 [COMMANDS.md](../../../docs/2-우리가한것/실행방법/ko/COMMANDS.md).

## 코드 규칙

RobosEasy 컨벤션 ([규칙.md](../../../규칙.md) 3부). 검사: `python3 .github/scripts/check_style.py`

## 상위

[../README.md](../README.md)
