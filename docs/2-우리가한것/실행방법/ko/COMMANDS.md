---
id: guide-commands-ko
title: 시뮬레이터별 명령어
type: guide
status: active
updated: 2026-10-12
tags: [commands, gazebo, mujoco, isaac, cheatsheet]
related: [index-howto, guide-commands-en, guide-simulation-ko, exp-0003, exp-0004, exp-0005, exp-0006, index-howto-ko, issue-0006, exp-0017, exp-0023]
---

# 시뮬레이터별 명령어

> English version: [en/COMMANDS.md](../en/COMMANDS.md). 두 문서는 내용이 같아야 한다.

빠른 시작은 [QUICKSTART.md](../../../../QUICKSTART.md).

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

# [컨테이너] 빌드 (호스트에서는 ./run.sh build-ws)
cd /home/dev/ws
colcon build --symlink-install
source install/setup.bash
```

**보행에 쓰는 공식 역기구학 서버** — ARM64 바이너리라 따로 띄운다 (docker compose 서비스 `ik`).

```bash
# [호스트]
cd ~/project_2026/rospider/docker
docker compose up -d ik          # 컨테이너 이름 rospider-ik. ./run.sh up이면 개발 컨테이너와 함께 뜬다
```

확인은 `docker logs rospider-ik` → `IK 서버 대기`. 서버 코드는 `ws/src/rospider_locomotion/tools/ik_server.py`.

---

## 1. Gazebo (Fortress)

### 띄우기

```bash
# [컨테이너] 방 월드 (벽·기둥·작업대·젠가 블록 3개) + 보행 노드 + 위치 추정
ros2 launch rospider_bringup sim.launch.py world:=room gui:=true mode:=odom
# mode:=none (보행만) | odom (+위치 추정, 기본) | slam (+SLAM, mapper:=toolbox|cartographer) | nav (+AMCL·Nav2, map:=<yaml>)
# 창 없이: gui:=false (기본)

# 낮은 단계 (시뮬레이터만. 인자 gui, x, y, z, yaw)
ros2 launch rospider_gazebo gazebo.launch.py \
  world:=$(ros2 pkg prefix rospider_gazebo)/share/rospider_gazebo/worlds/rospider_room.sdf
```

월드: `room`, `terrain`, `empty`, `tb3_house` (스폰 `x:=-1.0 y:=0.45`), `aws_small_house`
(처음 한 번 `ws/src/rospider_gazebo/tools/fetch_aws_small_house.sh`).

**성공 기준**: `ros2 control list_controllers`에 4개가 `active`. 전체 점검은
`ros2 run rospider_bringup contract_check --wait 60` (백엔드 계약 항목이 모두 PASS).

### 센서 확인

```bash
ros2 topic hz /scan_raw        # 라이다 원본 (500빔) → 약 10 Hz
ros2 topic hz /imu_corrected   # IMU 원본     → 약 50 Hz
ros2 topic hz /depth_cam/rgb/image_raw   # 카메라 (640×400, 수평 73.8°) → 약 12 Hz
```

### 걷기 + WASD

`sim.launch.py`가 보행 노드를 이미 띄운다. 낮은 단계 런치로 띄웠을 때만 창 1이 필요하다.

```bash
# [컨테이너] 창 1 — 보행 노드
ros2 run rospider_locomotion gait_node --ros-args --params-file src/rospider_locomotion/config/gait.yaml

# [컨테이너] 창 2 — 키보드 (이 창에서 W/A/S/D)
ros2 run rospider_locomotion teleop_wasd_node
```

보행 궤적은 공식 CmdVelGenerator다. 명령은 vx 0.12, vy 0.10, wz 0.6에서 자르고,
실제로는 명령의 약 1.9배로 걷는다 (0.027 m/s ≈ 50 mm/s, [실험-0016](../../실험-0016-공식보행궤적.md)).

### 상태 추정 (라이다 필터 → rf2o + IMU 필터 → EKF)

`sim.launch.py mode:=odom`(기본)이 띄운다. 따로 띄우려면:

```bash
ros2 launch rospider_navigation localization.launch.py   # RViz 없이: rviz:=false
ros2 topic hz /odom                                      # → 약 30 Hz
```

### SLAM으로 지도 만들기

```bash
ros2 launch rospider_bringup sim.launch.py mode:=slam
# 또는 따로: ros2 launch rospider_navigation slam.launch.py   # Humble 기본 (lifecycle:=false)
# 돌아다닌 뒤 저장
ros2 run nav2_map_server map_saver_cli -f src/rospider_navigation/maps/room \
  --ros-args -p use_sim_time:=true
```

TB3 House는 정해 둔 경로를 따라 걸으며 지도를 만들고 저장한다. 방이 여럿인 월드는 Cartographer로 딴다
(slam_toolbox는 지도가 일그러진다 — [이슈-0006](../../../5-막힌것/이슈-0006-SLAM-지도가-일그러짐.md)):

```bash
ros2 launch rospider_bringup sim.launch.py world:=tb3_house mode:=slam mapper:=cartographer x:=-1.0 y:=0.45
ros2 run rospider_navigation route_drive tb3_house --save ~/maps/tb3_house
```

### 자율주행 (Nav2)

**SLAM은 끄고** 띄운다 (AMCL이 map→odom을 낸다).

```bash
ros2 launch rospider_bringup sim.launch.py mode:=nav     # 기본 지도: maps/room.yaml, 다른 지도는 map:=<yaml>
# 또는 따로: ros2 launch rospider_navigation navigation.launch.py

# 로봇이 원점·정면에 있을 때 초기 위치
ros2 topic pub -1 /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
  '{header: {frame_id: map}, pose: {pose: {orientation: {w: 1.0}}}}'

# 목표점
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 0.8, y: 0.0}, orientation: {w: 1.0}}}}"
```

**성공 기준**: `SUCCEEDED`. 기본 설정(`nav2_legged.yaml`, 다리 오도메트리 EKF)으로 0.8 m 목표 82~86초, 오차 3 cm
([실험-0011](../../실험-0011-자율주행개선.md), 예전 자체 궤적). 공식 값 그대로 보려면 `params:=…/config/nav2.yaml`, `legged_ekf:=false`
(`navigation.launch.py` 인자, 설정 파일은 `src/rospider_navigation/config/`).

상태 추정이 맞는지 먼저 본다 (참값 대비, 회전 100 %·가짜 이동 0 cm면 정상):

```bash
ros2 run rospider_navigation odom_check
```

### 팔로 블록 집기 · 쌓기 (바닥 젠가 3층)

작업대는 치웠다. 바닥 네모 안에 층마다 3개씩, 층마다 90° 돌려 쌓는다 ([실험-0008](../../실험-0008-바닥젠가3층.md)).
IK 서버와 보행 노드가 떠 있어야 한다. **헤드리스로 띄운다** — GUI까지 켜면 손가락이 블록에 닿을 때
실시간 계수가 0.007까지 떨어진다 (막힌 곳 85).

```bash
ros2 launch rospider_bringup sim.launch.py mode:=none     # 방 월드, 창 없이, 보행 노드 포함

ros2 run rospider_task jenga_task setup    # 작업 자세(앞다리 벌리기) + 공급 더미 두 곳 + 바닥 네모
ros2 run rospider_task jenga_task build    # 9번 옮기기. 실패하면 거기서 멈춘다 — 이어서: --moves 4-9
ros2 run rospider_task jenga_task check    # 블록마다 최종 자리와의 차이
```

**성공 기준**: `check`에서 9개 모두 ✓ (5 mm·5° 안). 블록 하나에 약 70 s.
**아직 9개 한 번에 끝까지 간 적은 없다** — 처음 놓는 블록은 0.3~2.0 mm지만, 밀어 붙인 1층 블록이 5~8° 돈다.

화면은 쌓은 뒤 GUI 클라이언트를 붙여 본다: `ign gazebo -g`. 서버·화면·작업을 한 번에:
`bash src/rospider_gazebo/tools/show_jenga.sh` (흩뿌린 젠가는 `show_jenga.sh scatter 2`).

### 팔 카메라로 블록 찾아 집기 (위치를 주지 않고)

깊이는 쓰지 않는다 — 실기체 카메라는 0.3 m 안을 못 재는데 작업 영역까지 최대 0.29 m다
([실험-0009](../../실험-0009-카메라로찾아집기.md)). 컬러 영상 + 블록 윗면 높이로 계산한다.

```bash
ros2 run rospider_perception block_finder --truth --save /tmp/view.png   # 지금 팔 자세에서 찾기 (참값과 비교)
ros2 run rospider_task vision_pick --place 0.18 0.0 --yaw 90       # 관찰 자세 → 찾기 → 옮기기 (로봇 기준 m, °)
```

**성공 기준**: `놓인 자리 오차 … (통과)` — 5 mm·5° 안. 시뮬에서 0.7~1.2 mm.

### 험지 시험 (단·계단·경사)

`sim.launch.py`는 `gait.yaml`만 쓰므로 험지 보행은 낮은 단계로 띄운다.

```bash
ros2 launch rospider_gazebo gazebo.launch.py gui:=false \
  world:=$(ros2 pkg prefix rospider_gazebo)/share/rospider_gazebo/worlds/rospider_terrain.sdf
# 험지 보행: gait.yaml 뒤에 gait_rough.yaml을 겹쳐 쓴다 (발 들기 45 mm, 주기 2.4 s)
ros2 run rospider_locomotion gait_node --ros-args --params-file src/rospider_locomotion/config/gait.yaml \
  --params-file src/rospider_locomotion/config/gait_rough.yaml -p use_sim_time:=true
ros2 run rospider_gazebo terrain_test --seconds 45    # 줄 이름을 주면 그 줄만
```

**성공 기준** ([실험-0010](../../실험-0010-험지보행.md)): 험지 보행으로 단 40 mm·계단 30 mm×3·경사 25°까지 ✓, 50 mm 이상 ✗.

### 정리

```bash
bash src/rospider_gazebo/tools/stop_sim.sh
```

---

## 2. MuJoCo

**보류** (ADR-0007, 로컬 결정기록) — 아래는 보류 전 기록이다 (월드·패키지 경로만 새 구조로 고쳤다).

### 모델 만들기

```bash
# [컨테이너] URDF → MJCF. --world를 주면 Gazebo 방을 그대로 옮긴다
xacro src/rospider_description/urdf/rospider.xacro > /tmp/rospider.urdf
python3 src/rospider_sim/tools/make_mjcf.py --urdf /tmp/rospider.urdf \
  --out /tmp/rospider_room.mjcf --world src/rospider_gazebo/worlds/rospider_room.sdf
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
ros2 run rospider_locomotion gait_node --ros-args --params-file src/rospider_locomotion/config/gait.yaml \
  -p use_sim_time:=true
ros2 run rospider_locomotion teleop_wasd_node
ros2 launch rospider_navigation localization.launch.py rviz:=false
```

**Gazebo와 MuJoCo를 동시에 띄우지 말 것.** `/clock`과 센서 토픽이 겹친다.

---

## 3. Isaac Sim 6.1

```bash
# [호스트] 이미지 빌드 (한 번, 30~60분)
cd ~/project_2026/rospider/docker && ./run.sh isaac-build

# [호스트] 시뮬 URDF → USD (처음·URDF를 바꾼 뒤, 몇 분). Gazebo와 같은 시뮬 URDF (backend:=isaac)
cd ~/project_2026/rospider && ./ws/src/rospider_isaac/tools/isaac_sim.sh usd

# [호스트] IK 서버 + Isaac (방 월드). "준비됐다"까지 몇 분. 창 없이: HEADLESS=1, 월드: WORLD=room
./ws/src/rospider_isaac/tools/isaac_sim.sh start

# [호스트] ROS 쪽 전체 + WASD
./ws/src/rospider_isaac/tools/isaac_sim.sh drive
# 상태·정리: isaac_sim.sh status | stop
```

`drive` 대신 컨테이너 안에서 ROS 쪽만 띄울 수도 있다 (Gazebo는 꺼 둔다 — 같은 ROS_DOMAIN_ID):

```bash
# [컨테이너]
ros2 launch rospider_bringup sim.launch.py backend:=isaac
ros2 run rospider_bringup contract_check --wait 60
```

Isaac도 Gazebo와 같은 백엔드 계약을 낸다: `/clock`, `/joint_states`, `/imu_corrected`, `/scan_raw`(500빔),
카메라(640×400), 제어기 3개, 참값 `/sim/ground_truth`·`/sim/model_poses`, 서비스 `/sim/set_model_pose`·`/sim/grasp_assist`
([실험-0017](../../실험-0017-아이작백엔드계약.md), 계약 20/20).

**잘 되는 것**: 걷기, 다리 오도메트리·EKF (`gait_isaac.yaml` 배율), 순간이동·파지 보조.
**Isaac에서도 같은 설정으로 됨**: Cartographer SLAM·Nav2 다섯 목표 ([실험-0023](../../실험-0023-Isaac교차검증과위치추정.md)).
**아직 끝까지 안 해 본 것**: 흩뿌린 젠가 (진행 중, 실험-0023). 걷는 속도가 Gazebo와 달라 배율을 따로 둔다 ([실험-0017](../../실험-0017-아이작백엔드계약.md)).

---

## 막히면

| 증상 | 볼 곳 |
| --- | --- |
| 시뮬이 CPU 100%로 멈춘 것 같다 | [docs/5-막힌것/이슈-0001](../../../5-막힌것/이슈-0001-fortress-멈춤.md) — 충돌 메시 |
| 그 밖에 | [SIMULATION.md](SIMULATION.md) 막힌 곳 표 (97건) |
