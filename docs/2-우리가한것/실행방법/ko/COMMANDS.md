---
id: guide-commands-ko
title: 시뮬레이터별 명령어
type: guide
status: active
updated: 2026-10-05
tags: [commands, gazebo, mujoco, isaac, cheatsheet]
related: [index-howto, guide-commands-en, guide-simulation-ko, exp-0003, exp-0004, exp-0005, exp-0006, index-howto-ko]
---

# 시뮬레이터별 명령어

> English version: [en/COMMANDS.md](../en/COMMANDS.md). 두 문서는 내용이 같아야 한다.

**Ubuntu 22.04 + ROS 2 Humble에서 실제로 돌려 본 명령만 적는다.** 결과 수치는 각 실험 기록에 있다.

| 기호 | 뜻 |
| --- | --- |
| `[호스트]` | SSH로 들어온 서버 셸 (`~/project_2026/rospider`) |
| `[컨테이너]` | `docker compose ... exec rospider bash`로 들어간 셸 (`/home/dev/ws`) |

---

## 0. 공통 준비 (한 번)

```bash
# [호스트] 이미지 빌드 (22.04 + Humble + Fortress)
cd ~/project_2026/rospider/docker && ./run.sh build

# [호스트] 컨테이너 띄우고 들어가기
./run.sh shell

# [컨테이너] 공식 저장소 패키지 링크 + 빌드
cd /home/dev/ws
colcon build --packages-select rospider_description rf2o_laser_odometry rospider_sim
source install/setup.bash
```

**보행에 쓰는 공식 역기구학 서버** — ARM64 바이너리라 따로 띄운다.

```bash
# [호스트]
cd ~/project_2026/rospider
docker run -d --name rospider-ik --platform linux/arm64 --network host \
  -v $PWD/ws/hiwonder_rospider/src/driver/kinematics/kinematics:/k:ro \
  -v $PWD/ws/src/rospider_sim/tools:/tools:ro \
  python:3.10-slim python /tools/ik_server.py --kinematics /k
```

이미 떠 있으면 `docker start rospider-ik`. 확인은 `docker logs rospider-ik` → `IK 서버 대기`.

---

## 1. Gazebo (Fortress)

### 띄우기

```bash
# [컨테이너] 방 월드 (벽·기둥·작업대·젠가 블록 3개)
ros2 launch rospider_sim gazebo.launch.py \
  world:=install/rospider_sim/share/rospider_sim/worlds/rospider_room.sdf
# 창 없이: 끝에 gui:=false
```

**성공 기준**: `ros2 control list_controllers`에 4개가 `active`.

### 센서 확인

```bash
ros2 topic hz /scan_raw        # 라이다 원본  → 약 10 Hz
ros2 topic hz /imu_corrected   # IMU 원본     → 약 50 Hz
ros2 topic hz /depth_cam/rgb/image_raw   # 카메라 → 약 15 Hz
```

### 걷기 + WASD

```bash
# [컨테이너] 창 1 — 보행 노드
ros2 run rospider_sim gait_node --ros-args --params-file src/rospider_sim/config/gait.yaml

# [컨테이너] 창 2 — 키보드 (이 창에서 W/A/S/D)
ros2 run rospider_sim teleop_wasd_node
```

### 상태 추정 (라이다 필터 → rf2o + IMU 필터 → EKF)

```bash
ros2 launch rospider_sim localization.launch.py       # RViz 없이: rviz:=false
ros2 topic hz /odom                                   # → 약 30 Hz
```

### SLAM으로 지도 만들기

```bash
ros2 launch rospider_sim slam.launch.py               # Humble 기본 (lifecycle:=false)
# 돌아다닌 뒤 저장
ros2 run nav2_map_server map_saver_cli -f src/rospider_sim/maps/room \
  --ros-args -p use_sim_time:=true
```

### 자율주행 (Nav2)

**SLAM은 끄고** 띄운다 (AMCL이 map→odom을 낸다).

```bash
ros2 launch rospider_sim navigation.launch.py         # 기본 지도: maps/room.yaml

# 로봇이 원점·정면에 있을 때 초기 위치
ros2 topic pub -1 /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
  '{header: {frame_id: map}, pose: {pose: {orientation: {w: 1.0}}}}'

# 목표점
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 0.8, y: 0.0}, orientation: {w: 1.0}}}}"
```

**성공 기준**: `SUCCEEDED`. 기본 설정(`nav2_legged.yaml`, 다리 오도메트리 EKF)으로 0.8 m 목표 82~86초, 오차 3 cm
([실험-0011](../../실험-0011-자율주행개선.md)). 공식 값 그대로 보려면 `params:=…/config/nav2.yaml`, `legged_ekf:=false`.

상태 추정이 맞는지 먼저 본다 (참값 대비, 회전 100 %·가짜 이동 0 cm면 정상):

```bash
cd src/rospider_sim/tools && python3 odom_check.py
```

### 팔로 블록 집기 · 쌓기 (바닥 젠가 3층)

작업대는 치웠다. 바닥 네모 안에 층마다 3개씩, 층마다 90° 돌려 쌓는다 ([실험-0008](../../실험-0008-바닥젠가3층.md)).
IK 서버와 보행 노드가 떠 있어야 한다. **헤드리스로 띄운다** — GUI까지 켜면 손가락이 블록에 닿을 때
실시간 계수가 0.007까지 떨어진다 (막힌 곳 85).

```bash
ros2 launch rospider_sim gazebo.launch.py gui:=false \
  world:=install/rospider_sim/share/rospider_sim/worlds/rospider_room.sdf
ros2 run rospider_sim gait_node --ros-args --params-file src/rospider_sim/config/gait.yaml -p use_sim_time:=true

ros2 run rospider_task jenga_task setup    # 작업 자세(앞다리 벌리기) + 공급 더미 두 곳 + 바닥 네모
ros2 run rospider_task jenga_task build    # 9번 옮기기. 실패하면 거기서 멈춘다 — 이어서: --moves 4-9
ros2 run rospider_task jenga_task check    # 블록마다 최종 자리와의 차이
```

**성공 기준**: `check`에서 9개 모두 ✓ (5 mm·5° 안). 블록 하나에 약 70 s.
**아직 9개 한 번에 끝까지 간 적은 없다** — 처음 놓는 블록은 0.3~2.0 mm지만, 밀어 붙인 1층 블록이 5~8° 돈다.

화면은 쌓은 뒤 GUI 클라이언트를 붙여 본다: `ign gazebo -g`

### 팔 카메라로 블록 찾아 집기 (위치를 주지 않고)

깊이는 쓰지 않는다 — 실기체 카메라는 0.3 m 안을 못 재는데 작업 영역까지 최대 0.29 m다
([실험-0009](../../실험-0009-카메라로찾아집기.md)). 컬러 영상 + 블록 윗면 높이로 계산한다.

```bash
ros2 run rospider_perception block_finder --truth --save /tmp/view.png   # 지금 팔 자세에서 찾기 (참값과 비교)
ros2 run rospider_task vision_pick --place 0.18 0.0 --yaw 90       # 관찰 자세 → 찾기 → 옮기기 (로봇 기준 m, °)
```

**성공 기준**: `놓인 자리 오차 … (통과)` — 5 mm·5° 안. 시뮬에서 0.7~1.2 mm.

### 험지 시험 (단·계단·경사)

```bash
ros2 launch rospider_sim gazebo.launch.py gui:=false \
  world:=install/rospider_sim/share/rospider_sim/worlds/rospider_terrain.sdf
# 험지 보행: gait.yaml 뒤에 gait_rough.yaml을 겹쳐 쓴다 (발 들기 45 mm, 주기 2.4 s)
ros2 run rospider_sim gait_node --ros-args --params-file src/rospider_sim/config/gait.yaml \
  --params-file src/rospider_sim/config/gait_rough.yaml -p use_sim_time:=true
cd src/rospider_sim/tools && python3 terrain_test.py --seconds 45    # 줄 이름을 주면 그 줄만
```

**성공 기준** ([실험-0010](../../실험-0010-험지보행.md)): 험지 보행으로 단 40 mm·계단 30 mm×3·경사 25°까지 ✓, 50 mm 이상 ✗.

### 정리

```bash
bash src/rospider_sim/tools/stop_sim.sh
```

---

## 2. MuJoCo

### 모델 만들기

```bash
# [컨테이너] URDF → MJCF. --world를 주면 Gazebo 방을 그대로 옮긴다
xacro src/rospider_description/urdf/rospider.xacro > /tmp/rospider.urdf
python3 src/rospider_sim/tools/make_mjcf.py --urdf /tmp/rospider.urdf \
  --out /tmp/rospider_room.mjcf --world src/rospider_sim/worlds/rospider_room.sdf
python3 src/rospider_sim/tools/mj_check.py /tmp/rospider_room.mjcf     # → OK
```

### 띄우기 (센서·시계·관절 상태를 ROS로 낸다)

```bash
# 화면으로
MUJOCO_GL=glx python3 src/rospider_sim/tools/mj_teleop.py /tmp/rospider_room.mjcf
# 창 없이
python3 src/rospider_sim/tools/mj_teleop.py /tmp/rospider_room.mjcf --headless

# TF용 (Gazebo는 런치가 띄우지만 MuJoCo는 따로)
ros2 run robot_state_publisher robot_state_publisher /tmp/rospider.urdf \
  --ros-args -p use_sim_time:=true
```

### 걷기 + WASD · 상태 추정

Gazebo와 **같은 명령**이다. 토픽 이름이 같다.

```bash
ros2 run rospider_sim gait_node --ros-args --params-file src/rospider_sim/config/gait.yaml \
  -p use_sim_time:=true
ros2 run rospider_sim teleop_wasd_node
ros2 launch rospider_sim localization.launch.py rviz:=false
```

**Gazebo와 MuJoCo를 동시에 띄우지 말 것.** `/clock`과 센서 토픽이 겹친다.

---

## 3. Isaac Sim 5.1

```bash
# [호스트] 이미지 빌드 (한 번, 30~60분)
cd ~/project_2026/rospider/docker && ./run.sh isaac-build

# [호스트] URDF → USD (한 번, 몇 분). 원본 URDF를 그대로 쓴다
cd ~/project_2026/rospider && ./ws/src/rospider_sim/tools/isaac_sim.sh usd

# [호스트] IK 서버 + Isaac 창 (방 월드·IMU·라이다 포함). "준비됐다"까지 2분쯤
./ws/src/rospider_sim/tools/isaac_sim.sh start

# [호스트] 보행 노드 + WASD
./ws/src/rospider_sim/tools/isaac_sim.sh drive
```

Isaac이 내는 토픽은 Gazebo·MuJoCo와 같다: `/clock`, `/joint_states`, `/imu_corrected`(50 Hz), `/scan_raw`(450빔).
그래서 상태 추정은 Gazebo 절의 `localization.launch.py`를 그대로 쓴다 (`use_sim_time:=true`).

```bash
# [컨테이너] 상태 추정 (Isaac을 띄운 뒤)
cd /home/dev/ws && source install/setup.bash
xacro src/rospider_description/urdf/rospider.xacro > /tmp/rospider.urdf
ros2 run robot_state_publisher robot_state_publisher /tmp/rospider.urdf --ros-args -p use_sim_time:=true &
ros2 launch rospider_sim localization.launch.py rviz:=false
```

**잘 되는 것**: 걷기(직진 시 y 오차 5 mm 이내), 방, IMU·라이다, EKF.
팔·그리퍼 관절도 Gazebo와 같은 토픽(`/arm_controller/joint_trajectory`, `/gripper_controller/joint_trajectory`)으로 움직인다.
**아직 안 되는 것**: 블록 집기 (`arm_pick_node`이 쓰는 Gazebo DetachableJoint 대응이 없다).
참값은 Isaac 로그 한 줄에 `x, y, yaw`로 찍힌다 (`docker logs -f rospider-isaac-gui`).

---

## 막히면

| 증상 | 볼 곳 |
| --- | --- |
| 시뮬이 CPU 100%로 멈춘 것 같다 | [docs/5-막힌것/이슈-0001](../../../5-막힌것/이슈-0001-fortress-멈춤.md) — 충돌 메시 |
| 그 밖에 | [SIMULATION.md](SIMULATION.md) 막힌 곳 표 (97건) |
