---
id: guide-commands-en
title: Commands per simulator
type: guide
status: active
updated: 2026-10-12
tags: [commands, gazebo, mujoco, isaac, cheatsheet]
related: [index-howto, guide-commands-ko, guide-simulation-en, exp-0003, exp-0004, exp-0005, exp-0006, index-howto-en, issue-0006, exp-0017, exp-0023]
---

# Commands per simulator

> 한국어판: [ko/COMMANDS.md](../ko/COMMANDS.md). Keep both documents in sync.

Quick start: [QUICKSTART.md](../../../../QUICKSTART.md).

**Only commands actually run on Ubuntu 22.04 + ROS 2 Humble.** Measured results are in the experiment records.

| Tag | Meaning |
| --- | --- |
| `[host]` | the server shell you SSH into (`~/project_2026/rospider`) |
| `[container]` | a shell inside `docker compose ... exec rospider bash` (`/home/dev/ws`) |

---

## 0. Common setup (once)

```bash
# [host] build the image (22.04 + Humble + Fortress)
cd ~/project_2026/rospider/docker && ./run.sh build

# [host] start the container and enter it
./run.sh shell

# [container] build the packages (from the host: ./run.sh build-ws)
cd /home/dev/ws
colcon build --symlink-install
source install/setup.bash
```

**Official leg IK server used for walking** — an ARM64 binary, so it runs separately (docker compose service `ik`).

```bash
# [host]
cd ~/project_2026/rospider/docker
docker compose up -d ik          # container name rospider-ik. ./run.sh up starts it together with the dev container
```

Check with `docker logs rospider-ik` → `IK 서버 대기` (listening). The server code is `ws/src/rospider_locomotion/tools/ik_server.py`.

---

## 1. Gazebo (Fortress)

### Launch

```bash
# [container] room world (walls, pillars, worktable, three Jenga blocks) + gait node + localization
ros2 launch rospider_bringup sim.launch.py world:=room gui:=true mode:=odom
# mode:=none (gait only) | odom (+localization, default) | slam (+SLAM, mapper:=toolbox|cartographer) | nav (+AMCL and Nav2, map:=<yaml>)
# headless: gui:=false (default)

# low level (simulator only; args gui, x, y, z, yaw)
ros2 launch rospider_gazebo gazebo.launch.py \
  world:=$(ros2 pkg prefix rospider_gazebo)/share/rospider_gazebo/worlds/rospider_room.sdf
```

Worlds: `room`, `terrain`, `empty`, `tb3_house` (spawn `x:=-1.0 y:=0.45`), `aws_small_house`
(run `ws/src/rospider_gazebo/tools/fetch_aws_small_house.sh` once first).

**Success**: four controllers `active` in `ros2 control list_controllers`. Full check:
`ros2 run rospider_bringup contract_check --wait 60` (every backend-contract item PASS).

### Check sensors

```bash
ros2 topic hz /scan_raw        # raw lidar (500 beams) → about 10 Hz
ros2 topic hz /imu_corrected   # raw IMU     → about 50 Hz
ros2 topic hz /depth_cam/rgb/image_raw   # camera (640×400, 73.8° horizontal) → about 12 Hz
```

### Walking + WASD

`sim.launch.py` already starts the gait node. Window 1 is only needed with the low-level launch.

```bash
# [container] window 1 — gait node
ros2 run rospider_locomotion gait_node --ros-args --params-file src/rospider_locomotion/config/gait.yaml

# [container] window 2 — keyboard (press W/A/S/D here)
ros2 run rospider_locomotion teleop_wasd_node
```

The gait trajectory is the official CmdVelGenerator. Commands are clamped to vx 0.12, vy 0.10, wz 0.6,
and the robot walks about 1.9× the commanded speed (0.027 m/s ≈ 50 mm/s, [experiment 0016](../../실험-0016-공식보행궤적.md)).

### State estimation (lidar filter → rf2o + IMU filter → EKF)

`sim.launch.py mode:=odom` (default) starts it. To start it on its own:

```bash
ros2 launch rospider_navigation localization.launch.py   # without RViz: rviz:=false
ros2 topic hz /odom                                      # → about 30 Hz
```

### Build a map with SLAM

```bash
ros2 launch rospider_bringup sim.launch.py mode:=slam
# or on its own: ros2 launch rospider_navigation slam.launch.py   # Humble default (lifecycle:=false)
# after driving around, save
ros2 run nav2_map_server map_saver_cli -f src/rospider_navigation/maps/room \
  --ros-args -p use_sim_time:=true
```

In TB3 House the robot follows a fixed route, builds the map and saves it. Multi-room worlds are mapped with Cartographer
(the slam_toolbox map distorts — [issue 0006](../../../5-막힌것/이슈-0006-SLAM-지도가-일그러짐.md)):

```bash
ros2 launch rospider_bringup sim.launch.py world:=tb3_house mode:=slam mapper:=cartographer x:=-1.0 y:=0.45
ros2 run rospider_navigation route_drive tb3_house --save ~/maps/tb3_house
```

### Autonomous navigation (Nav2)

**Stop SLAM first** (AMCL provides map→odom).

```bash
ros2 launch rospider_bringup sim.launch.py mode:=nav     # default map: maps/room.yaml, others with map:=<yaml>
# or on its own: ros2 launch rospider_navigation navigation.launch.py

# initial pose, with the robot at the origin facing forward
ros2 topic pub -1 /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
  '{header: {frame_id: map}, pose: {pose: {orientation: {w: 1.0}}}}'

# goal
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 0.8, y: 0.0}, orientation: {w: 1.0}}}}"
```

**Success**: `SUCCEEDED`. With the defaults (`nav2_legged.yaml`, leg-odometry EKF) a 0.8 m goal takes 82–86 s with 3 cm error
([experiment 0011](../../실험-0011-자율주행개선.md), old own gait). For the vendor values use `params:=…/config/nav2.yaml` and `legged_ekf:=false`
(`navigation.launch.py` args; config files are in `src/rospider_navigation/config/`).

Check state estimation first (against ground truth; 100 % rotation and 0 cm fake travel is healthy):

```bash
ros2 run rospider_navigation odom_check
```

### Pick and stack blocks with the arm (floor Jenga, 3 layers)

The table is gone. Three blocks per layer are stacked inside the floor square, each layer turned 90°
([experiment 0008](../../실험-0008-바닥젠가3층.md)). The IK server and gait node must be running. **Launch
headless** — with the GUI on, the real-time factor drops to 0.007 whenever a finger touches a block (pitfall 85).

```bash
ros2 launch rospider_bringup sim.launch.py mode:=none     # room world, headless, includes the gait node

ros2 run rospider_task jenga_task setup    # work stance (front legs spread) + two supply piles + floor square
ros2 run rospider_task jenga_task build    # 9 moves; stops at the first failure — resume with --moves 4-9
ros2 run rospider_task jenga_task check    # each block against its final place
```

**Success**: `check` marks all 9 blocks ✓ (within 5 mm and 5°). About 70 s per block.
**All 9 in one run has not happened yet** — first-placed blocks land within 0.3–2.0 mm, but pushed layer-1 blocks turn 5–8°.

To look at the result, attach a GUI client afterwards: `ign gazebo -g`. Server, viewer and task in one go:
`bash src/rospider_gazebo/tools/show_jenga.sh` (scattered Jenga: `show_jenga.sh scatter 2`).

### Find and pick blocks with the arm camera (no positions given)

Depth is not used — the real camera cannot measure closer than 0.3 m and the work area is at most 0.29 m away
([experiment 0009](../../실험-0009-카메라로찾아집기.md)). Positions come from the colour image + the block top height.

```bash
ros2 run rospider_perception block_finder --truth --save /tmp/view.png   # find from the current arm pose (compared with ground truth)
ros2 run rospider_task vision_pick --place 0.18 0.0 --yaw 90       # observe → find → move (robot frame, m and °)
```

**Success**: `놓인 자리 오차 … (통과)` (placement error … pass) — within 5 mm and 5°. 0.7–1.2 mm in sim.

### Rough-terrain test (steps, stairs, ramps)

`sim.launch.py` only loads `gait.yaml`, so the rough gait uses the low-level launch.

```bash
ros2 launch rospider_gazebo gazebo.launch.py gui:=false \
  world:=$(ros2 pkg prefix rospider_gazebo)/share/rospider_gazebo/worlds/rospider_terrain.sdf
# Rough-terrain gait: layer gait_rough.yaml over gait.yaml (foot lift 45 mm, cycle 2.4 s)
ros2 run rospider_locomotion gait_node --ros-args --params-file src/rospider_locomotion/config/gait.yaml \
  --params-file src/rospider_locomotion/config/gait_rough.yaml -p use_sim_time:=true
ros2 run rospider_gazebo terrain_test --seconds 45    # pass lane names to run only those
```

**Success** ([experiment 0010](../../실험-0010-험지보행.md)): with the rough gait, steps up to 40 mm, stairs 30 mm × 3 and ramps up to 25° ✓; 50 mm and above ✗.

### Clean up

```bash
bash src/rospider_gazebo/tools/stop_sim.sh
```

---

## 2. MuJoCo

**On hold** (ADR-0007, local decision records) — the commands below are the record from before the hold (only world and package paths were updated to the new layout).

### Build the model

```bash
# [container] URDF → MJCF. --world copies the Gazebo room
xacro src/rospider_description/urdf/rospider.xacro > /tmp/rospider.urdf
python3 src/rospider_sim/tools/make_mjcf.py --urdf /tmp/rospider.urdf \
  --out /tmp/rospider_room.mjcf --world src/rospider_gazebo/worlds/rospider_room.sdf
python3 src/rospider_sim/tools/mj_check.py /tmp/rospider_room.mjcf     # → OK
```

### Launch (publishes sensors, clock and joint states to ROS)

```bash
# with a window
MUJOCO_GL=glx python3 src/rospider_sim/tools/mj_teleop.py /tmp/rospider_room.mjcf
# headless
python3 src/rospider_sim/tools/mj_teleop.py /tmp/rospider_room.mjcf --headless

# for TF (Gazebo launch starts this; MuJoCo needs it separately)
ros2 run robot_state_publisher robot_state_publisher /tmp/rospider.urdf \
  --ros-args -p use_sim_time:=true
```

### Walking + WASD · state estimation

**Same commands as Gazebo** — the topic names match.

```bash
ros2 run rospider_locomotion gait_node --ros-args --params-file src/rospider_locomotion/config/gait.yaml \
  -p use_sim_time:=true
ros2 run rospider_locomotion teleop_wasd_node
ros2 launch rospider_navigation localization.launch.py rviz:=false
```

**Do not run Gazebo and MuJoCo together.** `/clock` and the sensor topics collide.

---

## 3. Isaac Sim 6.1

```bash
# [host] build the image (once, 30–60 min)
cd ~/project_2026/rospider/docker && ./run.sh isaac-build

# [host] sim URDF → USD (first time and after URDF changes, a few minutes). Same sim URDF as Gazebo (backend:=isaac)
cd ~/project_2026/rospider && ./ws/src/rospider_isaac/tools/isaac_sim.sh usd

# [host] IK server + Isaac (room world). A few minutes until "ready". Headless: HEADLESS=1, world: WORLD=room
./ws/src/rospider_isaac/tools/isaac_sim.sh start

# [host] the whole ROS side + WASD
./ws/src/rospider_isaac/tools/isaac_sim.sh drive
# status and cleanup: isaac_sim.sh status | stop
```

Instead of `drive` you can start only the ROS side inside the container (keep Gazebo off — same ROS_DOMAIN_ID):

```bash
# [container]
ros2 launch rospider_bringup sim.launch.py backend:=isaac
ros2 run rospider_bringup contract_check --wait 60
```

Isaac provides the same backend contract as Gazebo: `/clock`, `/joint_states`, `/imu_corrected`, `/scan_raw` (500 beams),
camera (640×400), three controllers, ground truth `/sim/ground_truth` and `/sim/model_poses`, services `/sim/set_model_pose` and `/sim/grasp_assist`
([experiment 0017](../../실험-0017-아이작백엔드계약.md), contract 20/20).

**Works**: walking, leg odometry and EKF (`gait_isaac.yaml` scales), teleport and grasp assist.
**Also works in Isaac with the same settings**: Cartographer SLAM and the five Nav2 goals ([experiment 0023](../../실험-0023-Isaac교차검증과위치추정.md)).
**Not finished yet**: scattered Jenga (in progress, experiment 0023). Walking speed differs from Gazebo, so it has its own scales ([experiment 0017](../../실험-0017-아이작백엔드계약.md)).

---

## If stuck

| Symptom | Look at |
| --- | --- |
| The sim seems frozen at 100% CPU | [docs/5-막힌것/이슈-0001](../../../5-막힌것/이슈-0001-fortress-멈춤.md) — collision meshes |
| Anything else | [SIMULATION.md](SIMULATION.md) pitfalls table (97 entries) |
