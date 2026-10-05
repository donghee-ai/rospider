---
id: guide-commands-en
title: Commands per simulator
type: guide
status: active
updated: 2026-10-05
tags: [commands, gazebo, mujoco, isaac, cheatsheet]
related: [index-howto, guide-commands-ko, guide-simulation-en, exp-0003, exp-0004, exp-0005, exp-0006, index-howto-en]
---

# Commands per simulator

> 한국어판: [ko/COMMANDS.md](../ko/COMMANDS.md). Keep both documents in sync.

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

# [container] build the packages
cd /home/dev/ws
colcon build --packages-select rospider_description rf2o_laser_odometry rospider_sim
source install/setup.bash
```

**Official leg IK server used for walking** — an ARM64 binary, so it runs separately.

```bash
# [host]
cd ~/project_2026/rospider
docker run -d --name rospider-ik --platform linux/arm64 --network host \
  -v $PWD/ws/hiwonder_rospider/src/driver/kinematics/kinematics:/k:ro \
  -v $PWD/ws/src/rospider_sim/tools:/tools:ro \
  python:3.10-slim python /tools/ik_server.py --kinematics /k
```

If it already exists: `docker start rospider-ik`. Check with `docker logs rospider-ik` → `IK 서버 대기` (listening).

---

## 1. Gazebo (Fortress)

### Launch

```bash
# [container] room world (walls, pillars, worktable, three Jenga blocks)
ros2 launch rospider_sim gazebo.launch.py \
  world:=install/rospider_sim/share/rospider_sim/worlds/rospider_room.sdf
# headless: append gui:=false
```

**Success**: four controllers `active` in `ros2 control list_controllers`.

### Check sensors

```bash
ros2 topic hz /scan_raw        # raw lidar  → about 10 Hz
ros2 topic hz /imu_corrected   # raw IMU     → about 50 Hz
ros2 topic hz /depth_cam/rgb/image_raw   # camera → about 15 Hz
```

### Walking + WASD

```bash
# [container] window 1 — gait node
ros2 run rospider_sim gait_node --ros-args --params-file src/rospider_sim/config/gait.yaml

# [container] window 2 — keyboard (press W/A/S/D here)
ros2 run rospider_sim teleop_wasd_node
```

### State estimation (lidar filter → rf2o + IMU filter → EKF)

```bash
ros2 launch rospider_sim localization.launch.py       # without RViz: rviz:=false
ros2 topic hz /odom                                   # → about 30 Hz
```

### Build a map with SLAM

```bash
ros2 launch rospider_sim slam.launch.py               # Humble default (lifecycle:=false)
# after driving around, save
ros2 run nav2_map_server map_saver_cli -f src/rospider_sim/maps/room \
  --ros-args -p use_sim_time:=true
```

### Autonomous navigation (Nav2)

**Stop SLAM first** (AMCL provides map→odom).

```bash
ros2 launch rospider_sim navigation.launch.py         # default map: maps/room.yaml

# initial pose, with the robot at the origin facing forward
ros2 topic pub -1 /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
  '{header: {frame_id: map}, pose: {pose: {orientation: {w: 1.0}}}}'

# goal
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 0.8, y: 0.0}, orientation: {w: 1.0}}}}"
```

**Success**: `SUCCEEDED`. With the defaults (`nav2_legged.yaml`, leg-odometry EKF) a 0.8 m goal takes 82–86 s with 3 cm error
([experiment 0011](../../실험-0011-자율주행개선.md)). For the vendor values use `params:=…/config/nav2.yaml` and `legged_ekf:=false`.

Check state estimation first (against ground truth; 100 % rotation and 0 cm fake travel is healthy):

```bash
cd src/rospider_sim/tools && python3 odom_check.py
```

### Pick and stack blocks with the arm (floor Jenga, 3 layers)

The table is gone. Three blocks per layer are stacked inside the floor square, each layer turned 90°
([experiment 0008](../../실험-0008-바닥젠가3층.md)). The IK server and gait node must be running. **Launch
headless** — with the GUI on, the real-time factor drops to 0.007 whenever a finger touches a block (pitfall 85).

```bash
ros2 launch rospider_sim gazebo.launch.py gui:=false \
  world:=install/rospider_sim/share/rospider_sim/worlds/rospider_room.sdf
ros2 run rospider_sim gait_node --ros-args --params-file src/rospider_sim/config/gait.yaml -p use_sim_time:=true

ros2 run rospider_task jenga_task setup    # work stance (front legs spread) + two supply piles + floor square
ros2 run rospider_task jenga_task build    # 9 moves; stops at the first failure — resume with --moves 4-9
ros2 run rospider_task jenga_task check    # each block against its final place
```

**Success**: `check` marks all 9 blocks ✓ (within 5 mm and 5°). About 70 s per block.
**All 9 in one run has not happened yet** — first-placed blocks land within 0.3–2.0 mm, but pushed layer-1 blocks turn 5–8°.

To look at the result, attach a GUI client afterwards: `ign gazebo -g`

### Find and pick blocks with the arm camera (no positions given)

Depth is not used — the real camera cannot measure closer than 0.3 m and the work area is at most 0.29 m away
([experiment 0009](../../실험-0009-카메라로찾아집기.md)). Positions come from the colour image + the block top height.

```bash
ros2 run rospider_perception block_finder --truth --save /tmp/view.png   # find from the current arm pose (compared with ground truth)
ros2 run rospider_task vision_pick --place 0.18 0.0 --yaw 90       # observe → find → move (robot frame, m and °)
```

**Success**: `놓인 자리 오차 … (통과)` (placement error … pass) — within 5 mm and 5°. 0.7–1.2 mm in sim.

### Rough-terrain test (steps, stairs, ramps)

```bash
ros2 launch rospider_sim gazebo.launch.py gui:=false \
  world:=install/rospider_sim/share/rospider_sim/worlds/rospider_terrain.sdf
# Rough-terrain gait: layer gait_rough.yaml over gait.yaml (foot lift 45 mm, cycle 2.4 s)
ros2 run rospider_sim gait_node --ros-args --params-file src/rospider_sim/config/gait.yaml \
  --params-file src/rospider_sim/config/gait_rough.yaml -p use_sim_time:=true
cd src/rospider_sim/tools && python3 terrain_test.py --seconds 45    # pass lane names to run only those
```

**Success** ([experiment 0010](../../실험-0010-험지보행.md)): with the rough gait, steps up to 40 mm, stairs 30 mm × 3 and ramps up to 25° ✓; 50 mm and above ✗.

### Clean up

```bash
bash src/rospider_sim/tools/stop_sim.sh
```

---

## 2. MuJoCo

### Build the model

```bash
# [container] URDF → MJCF. --world copies the Gazebo room
xacro src/rospider_description/urdf/rospider.xacro > /tmp/rospider.urdf
python3 src/rospider_sim/tools/make_mjcf.py --urdf /tmp/rospider.urdf \
  --out /tmp/rospider_room.mjcf --world src/rospider_sim/worlds/rospider_room.sdf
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
ros2 run rospider_sim gait_node --ros-args --params-file src/rospider_sim/config/gait.yaml \
  -p use_sim_time:=true
ros2 run rospider_sim teleop_wasd_node
ros2 launch rospider_sim localization.launch.py rviz:=false
```

**Do not run Gazebo and MuJoCo together.** `/clock` and the sensor topics collide.

---

## 3. Isaac Sim 5.1

```bash
# [host] build the image (once, 30–60 min)
cd ~/project_2026/rospider/docker && ./run.sh isaac-build

# [host] URDF → USD (once, a few minutes). Uses the original URDF as is
cd ~/project_2026/rospider && ./ws/src/rospider_sim/tools/isaac_sim.sh usd

# [host] IK server + Isaac window (room world, IMU, lidar). About 2 min until "ready"
./ws/src/rospider_sim/tools/isaac_sim.sh start

# [host] gait node + WASD
./ws/src/rospider_sim/tools/isaac_sim.sh drive
```

Isaac publishes the same topics as Gazebo and MuJoCo: `/clock`, `/joint_states`, `/imu_corrected` (50 Hz), `/scan_raw` (450 beams).
So state estimation reuses `localization.launch.py` from the Gazebo section (`use_sim_time:=true`).

```bash
# [container] state estimation (after Isaac is up)
cd /home/dev/ws && source install/setup.bash
xacro src/rospider_description/urdf/rospider.xacro > /tmp/rospider.urdf
ros2 run robot_state_publisher robot_state_publisher /tmp/rospider.urdf --ros-args -p use_sim_time:=true &
ros2 launch rospider_sim localization.launch.py rviz:=false
```

**Works**: walking (y error within 5 mm when going straight), room, IMU, lidar, EKF.
Arm and gripper joints also move through the same topics as Gazebo (`/arm_controller/joint_trajectory`, `/gripper_controller/joint_trajectory`).
**Not yet**: block picking (no counterpart for the Gazebo DetachableJoint that `arm_pick_node` uses).
Ground truth is printed as `x, y, yaw` in each Isaac log line (`docker logs -f rospider-isaac-gui`).

---

## If stuck

| Symptom | Look at |
| --- | --- |
| The sim seems frozen at 100% CPU | [docs/5-막힌것/이슈-0001](../../../5-막힌것/이슈-0001-fortress-멈춤.md) — collision meshes |
| Anything else | [SIMULATION.md](SIMULATION.md) pitfalls table (97 entries) |
