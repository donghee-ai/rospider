---
id: guide-simulation-en
title: Bringing Up the Simulation (English)
type: guide
status: draft
updated: 2026-10-13
tags: [simulation, docker, mujoco, gazebo, isaac-sim, teleop, urdf]
related: [guide-setup-en, guide-simulation-ko, guide-remote-en, doc-simulation, pkg-sim, exp-0013, exp-0015, doc-environment, doc-urdf-changes, issue-0006, exp-0022, exp-0023]
---

# Bringing Up the ROSpider Simulation (English)

> 한국어판: [docs/2-우리가한것/실행방법/ko/SIMULATION.md](../ko/SIMULATION.md)
> Both documents must stay in sync. Do not edit only one side.

Quick start: [QUICKSTART.md](../../../../QUICKSTART.md).

**How to run ROSpider on a PC without the robot.** Build the dev container, check the model in
RViz, bring up physics in MuJoCo, then move on to Gazebo.

The order is **RViz → MuJoCo → Gazebo**. Each step needs more setup than the last.
MuJoCo is currently **on hold** (ADR-0007, local decision records) — section 4 can be skipped.
Every step ends with a "you are done when" check. Do not move on until you see it.

This document is written as the work happens. `status: draft` means it is not verified end to end yet.

---

## 0. Prerequisites

| Item | What you need | How to check |
| --- | --- | --- |
| OS | Ubuntu 24.04 (host) | `lsb_release -a` |
| Docker | Docker Engine + compose plugin | `docker compose version` |
| Display | An X session (you will open GUIs) | `echo $DISPLAY` shows something like `:0` |
| Disk | 10 GB free | `df -h /` |
| GPU | Not required, but faster with one | `nvidia-smi` |

**If `DISPLAY` is empty in your terminal**, no window will appear. Run `export DISPLAY=:0` first.

---

## 1. Get the sources

```bash
git clone https://github.com/rospider/rospider.git ~/rospider
cd ~/rospider/ws
git clone -b Jetson_Nano_ROS2 https://github.com/Hiwonder/ROSpider.git hiwonder_rospider
```

Leave the official repository in `ws/hiwonder_rospider/` and **do not edit it.**
Our own code lives in the `rospider_*` packages under `ws/src/` (list in [ws/src/README.md](../../../../ws/src/README.md)). The official clone is in `.gitignore`, so it never
lands in our repository.

Only two packages from the official repo are used here:

- `src/simulations/rospider_description` — URDF/xacro and meshes
- `src/simulations/robot_moveit_config` — MoveIt configuration (used in step 2)

---

## 2. Build the container

```bash
cd ~/rospider/docker
./run.sh build          # first time only, 10-20 minutes
./run.sh shell          # get a shell inside
```

Inside the container:

```bash
printenv ROS_DISTRO     # must print humble
ign gazebo --versions   # 6.x (Fortress)
python3 -c "import mujoco; print(mujoco.__version__)"
```

**You are done when** it prints `humble`, Gazebo 6.x and the mujoco version.

The container is **Ubuntu 22.04 + ROS 2 Humble + Gazebo Fortress** + MoveIt2 + MuJoCo (`rospider-dev:humble`),
the same distribution as the real robot and the official wiki. It was briefly 24.04 + Jazzy + Harmonic and was moved back
([experiment 0003](../../실험-0003-22.04이식.md), ADR-0006 (local decision records)).
Versions are listed in [the run environment](../../../3-사실과출처/실행환경.md).

---

## 3. Check the model in RViz (step 1)

Do **not** use the official launch files (`display.launch.py` and friends). See pitfall 7 below.
Start the nodes directly.

```bash
# inside the container, /home/dev/ws
ln -sfn ../hiwonder_rospider/src/simulations/rospider_description src/
colcon build --packages-select rospider_description
source install/setup.bash

xacro src/rospider_description/urdf/rospider.xacro > /tmp/rospider.urdf
check_urdf /tmp/rospider.urdf
```

If `check_urdf` prints `Successfully Parsed XML` and the root link `base_footprint`, the URDF is fine.

```bash
ros2 run robot_state_publisher robot_state_publisher /tmp/rospider.urdf &
ros2 run joint_state_publisher_gui joint_state_publisher_gui &
rviz2 -d src/rospider_description/rviz/view.rviz
```

**You are done when** RViz shows the spider-shaped robot and moving a slider moves only the
matching leg or arm segment.

Checklist:

- [ ] All meshes render (red text means a mesh path failed)
- [ ] All 18 leg joints move independently
- [ ] The 5 arm joints move, and the gripper's `r_joint` drives all 5 finger links together
- [ ] There is **no** camera pan joint (the camera is fixed to `link4`)

Observed on 2026-09-20 (RTX 3090 Ti):

- `check_urdf` passes, all 41 mesh references resolve
- `/joint_states` carries 29 joints — 18 legs + 5 arm + 6 gripper (`r_joint` plus its 5 followers)
- RViz runs on OpenGL 4.6 at 31 fps

![ROSpider in RViz](../images/01-rviz-model.png)

---

## 4. MuJoCo (step 2)

**On hold** (ADR-0007, local decision records) — what follows is the record from before the hold. The tools are still in `src/rospider_sim/tools/`.

Hand the URDF to MuJoCo as-is and **the robot hangs in the air doing nothing.** Four things are missing.

1. Mesh paths start with `file://` — MuJoCo does not know that scheme
2. There are no actuators — URDF has no concept of one
3. The root is welded to the world — without a `freejoint` gravity does nothing
4. There is no floor and no light — a URDF describes only the robot

`make_mjcf.py` fills in all four and writes an MJCF.

```bash
# inside the container, /home/dev/ws
xacro src/rospider_description/urdf/rospider.xacro > /tmp/rospider.urdf
python3 src/rospider_sim/tools/make_mjcf.py --urdf /tmp/rospider.urdf --out /tmp/rospider.mjcf
```

Success looks like this:

```
MuJoCo 로드 성공: body 52, joint 29, actuator 0
MJCF 저장: /tmp/rospider.mjcf
  freejoint를 붙인 루트 바디: base_footprint
  액추에이터 24개, mimic equality 5개 (이번에 추가 0개)
```

`actuator 0` is expected: **the URDF has no actuators**, which is why we add 24.
If the root body comes out as a leg (`coxa_LF`) instead of `base_footprint`, something is wrong —
see pitfall 8.

### Check that physics runs

```bash
python3 src/rospider_sim/tools/mj_check.py /tmp/rospider.mjcf
```

**You are done when** you see:

```
body 52, joint 30, actuator 24, equality 5
질량 합계 1.662 kg  (실측 3.2 kg — docs/3-사실과출처/하드웨어.md)
2.0초 뒤 몸통 높이 0.064 m, 잔여 속도 0.0001, 접촉 54개
OK
```

It commands the standing pose, runs 2 seconds, and checks the robot neither collapses nor blows up.

### Look at it

```bash
MUJOCO_GL=glx python3 src/rospider_sim/tools/mj_view.py /tmp/rospider.mjcf
```

The hexapod stands on its own six legs and casts a shadow. Drag with the mouse to orbit.

![ROSpider standing in MuJoCo](../images/02-mujoco-standing.png)

### Where the standing pose came from

The official default pose (`DEFAULT_POSE` in `build_in_pose.py`) is given as **foot positions in mm,
not joint angles**. Converting it needs the leg IK, which lives inside the aarch64-only
`kinematics.so` and cannot run on a PC. So we searched for the angles ourselves.

A grid search settled on **femur −0.9 rad, tibia +0.7 rad, coxa 0**: body height 0.064 m with
residual velocity 0. The official standing height is 70 mm, so that is in the right range.
These values and the gains are tunables in `rospider_sim/config/mujoco.yaml`. Raise `kp` if it sags, lower it if it shakes.

---

## 5. Gazebo (step 3)

The official URDF has no `<gazebo>` tags, no sensors and no `ros2_control` for the 18 leg joints.
**The official files stay untouched**; `rospider_sim_description/urdf/rospider_sim.urdf.xacro` wraps them and fills the gaps
(`backend:=gazebo|isaac` — only the ros2_control hardware plugin changes).

- `ros2_control` over 24 joints (18 legs + 5 arm + 1 gripper). The 5 finger joints are state-only
- The `gz_ros2_control` plugin plus `rospider_sim_description/config/ros2_controllers.yaml`
- Three sensors: `gpu_lidar` 500 beams at 10 Hz, `imu` 250 Hz (`imu_lowpass_node` brings it to 50 Hz), `rgbd_camera` 640×400, 73.8° horizontal, 12 Hz
  (sources in the [URDF change log](../../URDF수정기록.md))
- The standing pose is read from `rospider_sim_description/config/stance.yaml` as initial values

```bash
# inside the container, /home/dev/ws
colcon build --symlink-install
source install/setup.bash
ros2 launch rospider_bringup sim.launch.py gui:=true     # room world + gait + localization
# simulator only (default empty world): ros2 launch rospider_gazebo gazebo.launch.py
```

`sim.launch.py` arguments: `world:=room|terrain|empty|tb3_house|aws_small_house` (or an `.sdf` path), `gui:=true`,
`mode:=none|odom|slam|nav` (gait only / +localization / +SLAM / +AMCL and Nav2), `mapper:=toolbox|cartographer` (SLAM, default toolbox = vendor), `map:=<yaml>`, `x`, `y`, `yaw` (spawn), `backend:=gazebo|isaac`.
`gazebo.launch.py` arguments: `gui`, `world:=<path.sdf>`, `x`, `y`, `z:=0.20` (spawn height), `yaw`, `verbosity:=4`.
TB3 House spawns at `x:=-1.0 y:=0.45`. For AWS Small House run `ws/src/rospider_gazebo/tools/fetch_aws_small_house.sh` once first.

![ROSpider spawned in Gazebo](../images/03-gazebo-spawned.png)

### Check it works

```bash
ros2 control list_controllers
ros2 run rospider_gazebo gz_check 12
ros2 run rospider_bringup contract_check --wait 60   # the whole backend contract (topics, controllers, /sim/* services, TF)
```

**You are done when** you see (an older sample output; `contract_check` prints PASS per item):

```
joint_state_broadcaster  active
leg_controller           active
arm_controller           active
gripper_controller       active

12.0초 측정
  OK  /joint_states                 160.44 Hz  (최소 20.0 Hz)
  OK  /imu                           80.22 Hz  (최소 3.0 Hz)
  OK  /scan                           8.08 Hz  (최소 0.2 Hz)
  OK  /depth_cam/rgb/image_raw       12.16 Hz  (최소 3.0 Hz)
OK
```

Real-time factor measured 0.88 (RTX 3090 Ti: 8.8 s of sim time per 10 s of wall clock).
**Do not trust the RTF percentage in the GUI corner** — it is an instantaneous value and can read 1.81%.
Measure how far `/clock` advances instead.

### Shutting down

```bash
bash src/rospider_gazebo/tools/stop_sim.sh
```

Leftover processes break the next run. See pitfall 12.

### Making it walk

The official gait code `kinematics.so` is a **compiled aarch64 binary with no source**. It cannot be
called directly on an x86 PC — but it is not unusable. **Run just that piece in an ARM64 container**
(qemu emulation) and ask it over TCP. The math is light enough: measured **18,600 calls per second**,
which is **62×** what gait control needs (50Hz × 6 legs = 300/s).

```
/cmd_vel ─→ gait_node (x86) ─TCP→ ik_server (ARM64, official CmdVelGenerator trajectory + IK)
                    └─→ /leg_controller/joint_trajectory ─→ Gazebo
```

**1. Start the IK server** (on the host, once)

```bash
cd ~/rospider/docker
docker compose up -d ik    # container rospider-ik (ws/src/rospider_locomotion/tools/ik_server.py). ./run.sh up starts it too
```

**2. Gait node** (inside the container, with Gazebo running) — already running if you used `sim.launch.py`

```bash
ros2 run rospider_locomotion gait_node --ros-args --params-file src/rospider_locomotion/config/gait.yaml
ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.04}}'
```

**You are done when** the six legs lift in two alternating groups of three and the body moves forward.
Check the pose with `gz topic -e -t /world/rospider/dynamic_pose/info -n 1`.

Measured (RTX 3090 Ti, old own gait):

| Command | Travel in 15 s | Measured speed |
| --- | ---: | ---: |
| 0.2 m/s | 0.279 m | 18.6 mm/s |
| 0.5 m/s | 0.344 m | 22.9 mm/s (stride clamped) |

The gait now uses the official CmdVelGenerator trajectory (`trajectory: official` in `gait.yaml`, [experiment 0016](../../실험-0016-공식보행궤적.md)).
Commands are clamped like the official `move_controller.py` to vx 0.12, vy 0.10 m/s and wz 0.6 rad/s, and the robot walks about 1.9×
the commanded speed (controllers in open loop, experiment 0016). The real robot is specified at 30–50 mm/s. The default walking command lives in `src/rospider_locomotion/config/walk.yaml`, the gait knobs in `gait.yaml`.

**Knobs**

| Value | Default | Raise it | Lower it |
| --- | --- | --- | --- |
| `max_linear_x` · `max_linear_y` · `max_angular_z` | 0.12 · 0.10 · 0.6 | accepts faster commands (beyond the official values) | clamps commands earlier |
| `cycle_seconds` | 1.0 (official `cmd_period` default) | slower, more stable | faster. With the old own gait it fell over at 1.0 (pitfall 25) |
| `max_step_mm` | 65 (official manual range 0–65) | [own gait only] longer stride, faster; too long and IK cannot reach | safer but slower |
| `step_length_mm_per_mps` | 700 | [own gait only] bigger stride per command | smaller |

**The official IK and the URDF disagree by 25 mm.** `tools/calibrate_signs.py` shows the signs map
straight through (+1, +1, +1), but the feet land 25 mm further out than the official coordinates ask.
The link lengths inside the official IK differ from the URDF. Walking is fine; precise foot placement
is not.

### Out of scope here

(As of when this section was written. Rough terrain came later in [experiment 0010](../../실험-0010-험지보행.md) and [experiment 0014](../../실험-0014-계단오르내리기와울퉁불퉁한바닥.md).)
**Rough terrain and balance are not covered.** Flat-ground walking and turning work. Stairs, slopes and
fall recovery are out of scope, as is walking while using the arm.

---

## 6. Isaac Sim (step 4)

Isaac Sim **6.1** uses a **separate image**, `rospider-isaac:humble`: `rospider-dev:humble` with only Isaac Sim on top
as a venv (`/opt/isaac-venv`), so the OS, ROS and workspace stay the same. It is large (45 GB), so it is not the
everyday image. Versions are in [실행환경](../../../3-사실과출처/실행환경.md); why 6.1 is in
[ADR-0008](../../../../결정기록/ADR-0008-isaac-sim-61.md) — with driver 595, 5.1 crashes in the renderer.
(The earlier 5.1 build used a Python 3.11 venv; pitfalls 51–52 below are from that time.)

```bash
cd ~/rospider/docker
./run.sh isaac-build     # 30-60 min, needs 40GB of free disk
```

### URDF to USD

Run **on the host** once, and again after URDF changes. It takes the same sim URDF as Gazebo (`rospider_sim.urdf.xacro` expanded with `backend:=isaac`
by `ros2 run rospider_sim_description make_sim_urdf`) and converts it with `rospider_isaac/tools/make_usd.py`
(masses and joint limits from `hardware` in `rospider_sim_description`).

```bash
cd ~/rospider
./ws/src/rospider_isaac/tools/isaac_sim.sh usd     # build/sim51/rospider.usd (a few minutes; folder name kept from 5.1)
```

To check physics alone, run `rospider_isaac/tools/isaac_check.py <usd>` inside the Isaac image — it prints 29 joints and the body height
after two seconds. 29 joints is the same count MuJoCo and Gazebo report.
When comparing the body height with MuJoCo, note the reference link differs (MuJoCo `base_footprint`, Isaac `base_link`).

![ROSpider in Isaac Sim](../images/04-isaac-usd.png)

### Driving it with WASD in Isaac Sim

Gazebo has `gz_ros2_control` to consume joint commands; **Isaac Sim has no such thing.**
`topic_based_ros2_control` with the same controllers as Gazebo fills that gap, and inside Isaac `rospider_isaac/tools/isaac_bridge.py`
(formerly `isaac_teleop.py`) applies `/isaac_joint_commands` to the articulation and publishes `/isaac_joint_states`, sensors and ground truth
([experiment 0017](../../실험-0017-아이작백엔드계약.md)). The gait node and the
official IK are the same ones used with Gazebo. **Only the simulator is swapped.**

```
keyboard (teleop_wasd_node) ─/cmd_vel→ gait_node ─TCP→ ik_server (ARM64, official IK)
                                     └─/leg_controller/joint_trajectory→ controllers (topic_based_ros2_control)
                                                    ⇄ /isaac_joint_* ⇄ isaac_bridge.py → Isaac
```

One script brings up all three containers. Run it **on the host**.

```bash
cd ~/rospider
./ws/src/rospider_isaac/tools/isaac_sim.sh start   # IK server (compose ik) + Isaac (minutes). Headless: HEADLESS=1, world: WORLD=room
./ws/src/rospider_isaac/tools/isaac_sim.sh drive   # whole ROS side (sim.launch.py backend:=isaac) + WASD. Press keys in this terminal
```

Instead of `drive` you can start only the ROS side in the container with `ros2 launch rospider_bringup sim.launch.py backend:=isaac`
and check it with `ros2 run rospider_bringup contract_check --wait 60` (keep Gazebo off — same ROS_DOMAIN_ID).

```
W forward   S back   A turn left   D turn right
Q strafe left   E strafe right   space stop   +/- speed   Ctrl+C quit
```

`./ws/src/rospider_isaac/tools/isaac_sim.sh stop` shuts it down, `status` shows what is up.
To see the window from elsewhere: [Viewing the server screen remotely](REMOTE.md).

![ROSpider walking in Isaac Sim](../images/05-isaac-wasd.png)

**This means it worked**: the six legs lift in two alternating groups of three and the camera
follows the robot. The container log printed one line every two seconds (the log and measurements below are from the old `isaac_teleop.py` and own gait).

```
  76.0s  높이 0.075 m  이동 0.610 m  명령 990건  실시간계수 0.62
     (sim time, body height, distance moved, commands received, real-time factor)
```

Measured (RTX 3090 Ti, default settings):

| Item | Value |
| --- | ---: |
| Joints | 29 (same as MuJoCo and Gazebo) |
| Standing height | 0.075 m (matches the official `INITIAL_HEIGHT` of 70mm) |
| Real-time factor | 0.57 – 0.65 |
| Forward (0.2 m/s command) | about 0.18 m/s in simulated time |
| After a stop command | the distance stops dead (it does not drift) |

**Isaac and Gazebo used to walk at very different speeds** (the same gait command gave about 180 mm/s in Isaac and
62 mm/s in Gazebo, old own gait); the published figure is 30–50 mm/s. We first blamed contact handling, but the cause was that our
`gait_node` **did not use the official gait trajectory generator** (only the official IK) and computed the step length with its own formula
([confirmed facts](../../../3-사실과출처/확인한사실.md) section 5). After switching to the official CmdVelGenerator
([experiment 0016](../../실험-0016-공식보행궤적.md)) a vx 0.04 command gives 49.7 mm/s in Gazebo and 60.5 mm/s in Isaac —
Isaac is 17–22 % faster ([experiment 0017](../../실험-0017-아이작백엔드계약.md)). Isaac's leg-odometry scales live in `gait_isaac.yaml`.

**Walking speed follows the real-time factor.** The gait node sends 50Hz on the wall clock, so if
the simulator runs slower, the gait is effectively faster inside the simulation. That is why we
render only once every four physics steps (`render_every` in `rospider_isaac/config/isaac.yaml`). With 1 the
real-time factor drops to 0.33.

### Driving it with WASD in MuJoCo (on hold)

MuJoCo does not know about ROS either. Same structure as Isaac: `tools/mj_teleop.py` takes joint
commands and writes them to the actuators. The gait node and the official IK are unchanged —
**only the simulator is swapped again.**

MuJoCo actuator names equal the joint names (that is how `make_mjcf.py` creates them), so the
lookup is by name.

```bash
# window 1 — the simulator (inside the container, needs a display)
MUJOCO_GL=glx python3 src/rospider_sim/tools/mj_teleop.py /tmp/rospider.mjcf

# window 2 — gait + teleop (inside the container). The same two nodes as Gazebo and Isaac
ros2 run rospider_locomotion gait_node --ros-args --params-file src/rospider_locomotion/config/gait.yaml &
ros2 run rospider_locomotion teleop_wasd_node
```

The official IK server (`rospider-ik`) must be up; start it with the command in section 5.

![ROSpider walking in MuJoCo](../images/06-mujoco-wasd.png)

Measured:

| Item | Value |
| --- | ---: |
| Real-time factor | **1.00** (the lightest of the three) |
| Body height | 0.076 m |
| Forward (0.2 m/s command) | about 175 mm/s |
| After a stop command | stops dead |

**Isaac and MuJoCo agree** (height 0.075 m, 175 vs 180 mm/s), so the two simulators corroborate
each other. Only Gazebo differs at 18.6 mm/s, because its collision shapes are the original meshes
and the feet slip.

**Height is measured at the body (`base_link`).** The root frame `base_footprint` sits at foot
level, so lowering the body into the official pose gives values like −0.04 m and looks like a
collapse. It is standing.

## 7. Sensors, state estimation and RViz

So far the robot walked. This is the step where **it knows where it is.**
The structure is the official one — what the official `driver/controller` does, moved into the sim.

```
/scan_raw ─→ laser_filters ─/scan→ rf2o ─/odom_rf2o→ ┐
                                                     ├─ ekf_node ─→ /odom + TF
/imu_corrected ─→ imu_filter_madgwick ─/imu─────────┘
```

**The real robot's chain, moved over stage by stage.**

| Real robot | Sim |
| --- | --- |
| LD19 driver → `/scan_raw` | gz lidar, 500 beams → `/scan_raw` |
| `laser_filters` (0.2–15 m) → `/scan` | same config plus the angle crop the driver used to do |
| `ros_robot_controller/imu_raw` → `imu_calib` → `imu_corrected` | gz IMU at 250 Hz → `imu_lowpass_node` → `imu_corrected` (50 Hz) |
| `imu_filter_madgwick` → `/imu` | same node, same parameters |
| `rf2o` + `ekf_node` → `/odom` | same |

The sim-only `imu_lowpass_node` (`rospider_gazebo`) takes the place of `imu_calib` (the real IMU's **bias correction**) — the gz IMU
has a gyro bias too, so the node averages each axis while standing still and subtracts it (pitfalls 99 and 121).

**What the EKF trusts** — official `ekf.yaml`: rf2o's vx and vyaw and the IMU's yaw and vyaw only; **no leg odometry**.
The default overlay `ekf_legged.yaml` (`legged_ekf:=true`): forward and sideways speed from leg odometry (`/odom_gait`),
turning from the **gyro yaw rate only**. rf2o gets both forward speed and turn rate wrong while turning, so its input is off (pitfalls 95 and 119).

### Preparation

`rf2o_laser_odometry` is built from source rather than taken from apt (a choice made when Jazzy had no binary). Clone and build it once.

```bash
# on the host
git clone --depth 1 -b ros2 https://github.com/MAPIRlab/rf2o_laser_odometry.git \
  ws/src/rf2o_laser_odometry
# inside the container
colcon build --symlink-install   # includes rf2o_laser_odometry
```

### Bringing it up

An empty world **cannot be used to verify state estimation**: the lidar sees nothing and rf2o only
repeats `Eigensolver couldn't find a solution`. Use our room world with walls and pillars.
(The figures and results below were made in the Jazzy era with the Nav2 warehouse world `nav2_minimal_tb4_sim`, which is not part of a Humble install.)

```bash
# inside the container, /home/dev/ws — room world + gait + state estimation + RViz
ros2 launch rospider_bringup sim.launch.py world:=room gui:=true mode:=odom rviz:=true

# to start the pieces separately (gait node: section 5)
ros2 launch rospider_gazebo gazebo.launch.py \
  world:=$(ros2 pkg prefix rospider_gazebo)/share/rospider_gazebo/worlds/rospider_room.sdf
ros2 launch rospider_navigation localization.launch.py     # another window — state estimation + RViz
```

![Lidar and state estimation in the warehouse](../images/07-rviz-localization.png)

**This means it worked**: RViz shows the robot model, the lidar points trace shelves and walls, and
as it walks the green arrows (`/odom`) leave a trail behind it.

### How accurate

Driven straight at 0.2 m/s for 25 seconds, compared against the true pose from Gazebo.

| | Distance | Error |
| --- | ---: | ---: |
| Truth (Gazebo) | 1.330 m | — |
| EKF (`/odom`) | 1.350 m | **+1.5%** |
| rf2o raw | 1.371 m | +3.1% |

The EKF beats raw rf2o because the IMU's yaw holds the heading.
**Before the real filter chain was in place the error was −29%.** Dropping returns below 0.2 m, as
the official filter does, removes the robot's own legs from the scan. The official settings have a reason.

### Sensors

| Topic | What | Rate | Frame |
| --- | --- | ---: | --- |
| `/scan_raw` | raw lidar, 500 beams over 360°, 0.05–12 m | 10 Hz | `lidar_frame` |
| `/scan` | after filtering (0.2–15 m, front 240°) | 10 Hz | `lidar_frame` |
| `/imu_corrected` | raw IMU (where the real calibration output goes) | 50 Hz | `imu_link` |
| `/imu` | madgwick filter output | 50 Hz | `imu_link` |
| `/depth_cam/rgb/image_raw` | colour 640×400, 73.8° horizontal | 12 Hz | `depth_cam_lens` |
| `/depth_cam/depth/points` | point cloud | 12 Hz | `depth_cam_lens` |
| `/odom_rf2o` | laser odometry | 5 Hz | `odom` |
| `/odom` | **EKF estimate** | 30 Hz | `odom` |

**The sensor values follow the real hardware.**

| Item | Real robot | Sim |
| --- | --- | --- |
| Lidar | **STL-19P D500** — vendor spec 5,000 points/s, 0.03–12 m. The official code launches the LD19 driver (LD19: 4,500 points/s, 0.02–12 m) ([hardware](../../../3-사실과출처/하드웨어.md)) | 500 beams at 10 Hz, 0.05–12 m (formerly 450 beams) |
| Angle crop | the driver discards 120–240° (`enable_angle_crop_func`) | `laser_filters` discards the same sector |
| Range filter | `laser_filters`, 0.2–15 m | same config file |
| IMU | `ros_robot_controller` publishes every 0.02 s (50 Hz) | 50 Hz |
| Depth camera | Aurora930 Pro — body-text spec 640×400 @12 fps, 73.8° horizontal, recognition 0.3–3 m. The wiki says 71° horizontal and 5–15 fps, so the sources differ ([hardware](../../../3-사실과출처/하드웨어.md)) | 640×400, 73.8° horizontal, 12 Hz (formerly 71° and 15 Hz). Sensor renderer **ogre2** — ogre produced an empty scene (pitfall 90) |

**Exactly one value differs.** The lidar minimum range is **0.05 m** rather than 0.02. In simulation
the lidar sees **its own housing** (about 3 cm radius) — back then 204 of 450 beams stopped at 2–3 cm. The real
sensor does not see its own housing. gz uses this value as a near clipping plane, so 0.05 removes the
housing while the legs stay visible, and the legs are filtered at 0.2 m exactly as on the real robot.

The angle crop assumes **0° points forward**. The driver's angular convention needs checking against
the real robot.

### Not done yet

SLAM (`slam_toolbox`) and Nav2 are not wired up. `/odom` and TF exist, so they are the next step;
the official repository already carries `slam/` and `navigation/` packages with RViz configs.

## 8. Building a map with SLAM

With `/odom` and TF in place, SLAM only has to sit on top. Same `slam_toolbox` as the official stack.

```
/scan + TF(odom→base_footprint) ─→ sync_slam_toolbox_node ─→ /map + TF(map→odom)
```

`rospider_navigation/config/slam.yaml` is the official `slam/config/slam.yaml` verbatim, with `use_sim_time` added.

```bash
# with Gazebo and the state estimation already running (all in one: ros2 launch rospider_bringup sim.launch.py mode:=slam)
ros2 launch rospider_navigation slam.launch.py

# after driving around, save the map
ros2 run nav2_map_server map_saver_cli -f ~/ws/build/sim/warehouse_map
```

![Warehouse map built with SLAM](../images/08-slam-map.png)

**On Humble slam_toolbox is a plain node**, so it starts like the official launch (`slam.launch.py` default `lifecycle:=false`).
On Jazzy it was a **lifecycle node**: started as a plain `Node` it sat in `unconfigured` with no topics, no map and
**no error message either** (`ros2 lifecycle get /slam_toolbox` showed it). For that case `lifecycle:=true` starts a
`LifecycleNode` and emits configure → activate itself.

Result (warehouse world, roughly two minutes of driving):

| Item | Value |
| --- | ---: |
| Map size | 24.6 × 24.4 m (5 cm cells) |
| Occupied cells | 4,731 |
| Explored free space | 84,744 cells (about 212 m²) |
| Unknown | 150,621 cells |
| `/map` updates | 0.5 Hz (`map_update_interval: 2.0`) |

This map was built with a lidar that only sees the front 240°. Nothing behind gets mapped until the
robot passes the same place again — the real robot works under the same constraint.

### Next

In TB3 House the robot follows a fixed route, builds the map and saves it. In multi-room worlds like this the
slam_toolbox map distorts, so we use **Cartographer 2D** ([issue 0006](../../../5-막힌것/이슈-0006-SLAM-지도가-일그러짐.md); results in
[experiment 0022](../../실험-0022-SLAM매칭벌점.md), Isaac in [experiment 0023](../../실험-0023-Isaac교차검증과위치추정.md)):

```bash
ros2 launch rospider_bringup sim.launch.py world:=tb3_house mode:=slam mapper:=cartographer x:=-1.0 y:=0.45
ros2 run rospider_navigation route_drive tb3_house --save ~/maps/tb3_house
```

With a map, Nav2 gives goal-directed navigation: `ros2 launch rospider_bringup sim.launch.py mode:=nav map:=<map.yaml>`
(or `ros2 launch rospider_navigation navigation.launch.py`). Commands and results are in [COMMANDS.md](COMMANDS.md) and [experiment 0011](../../실험-0011-자율주행개선.md); the five TB3 House goals in [experiment 0023](../../실험-0023-Isaac교차검증과위치추정.md).

---

## Pitfalls

Only things actually hit during this work. Add a row when you hit a new one.

| # | Symptom | Cause | Fix |
| --- | --- | --- | --- |
| 1 | `./run.sh` dies immediately on every subcommand with `bash: UID: readonly variable` | `UID` is a read-only bash builtin. `export UID=...` fails and `set -e` kills the script | Renamed to `HOST_UID`/`HOST_GID`, updated the compose build args |
| 2 | The image build cannot find `libgl1-mesa-glx` | That package is gone on Ubuntu 24.04 | Use `libgl1 libglx-mesa0` |
| 3 | `pip3 install` stops with `Cannot uninstall psutil ... RECORD file not found` | 24.04 enforces PEP 668; `open3d` tries to overwrite the apt-installed `psutil` | Added `--break-system-packages`, moved numpy/scipy/opencv/yaml to apt, dropped `open3d` |
| 4 | Build fails late with `unable to find user dev: no matching entries in passwd file` | The 24.04 base image already owns UID 1000 (`ubuntu`), so `useradd` fails; `\|\| true` hid it | Delete that UID's owner first and drop the `\|\| true` |
| 5 | `ros2: command not found` inside the container (works in a GUI shell) | Ubuntu's `.bashrc` returns on line one for non-interactive shells | Write the same lines to `/etc/profile.d/10-rospider.sh` |
| 6 | The `/tmp/rospider.urdf` you generated is gone | `--force-recreate` resets `/tmp`; only `/home/dev/ws` is a host mount | Re-run `xacro`; keep lasting files under `/home/dev/ws` |
| 7 | The official `display.launch.py` dies with `KeyError: 'need_compile'` | It requires that variable, falls back to the on-robot path otherwise, defaults `use_sim_time` to true, and `rviz.launch.py` imports an undeclared `nav2_common` | Start the three nodes directly (section 3) |
| 8 | The MJCF root body is `coxa_LF` and there are only 30 bodies | MuJoCo fuses fixed-joint links into the world, absorbing the torso | Inject `<mujoco><compiler fusestatic="false" .../></mujoco>`. Correct output: 52 bodies, root `base_footprint` |
| 9 | `mj_check.py` fails with `equality 10개, 5개여야 한다` | MuJoCo 3.13 already converts URDF `<mimic>` into equality constraints | Only add the ones that are missing |
| 10 | In MuJoCo the body sits at 0.019 m on the floor | All joint targets at 0 means straight legs and a collapse. A URDF has no standing pose | Command `stance` from `config/mujoco.yaml` (femur −0.9, tibia +0.7) |
| 11 | The Gazebo launch dies with `executed command showed stderr output ... load_yaml() directly is deprecated` | launch's `Command()` treats any stderr as failure | Use `xacro.load_yaml(...)` instead of `load_yaml(...)` |
| 12 | The spawn succeeds but `/controller_manager` never appears | A `robot_state_publisher` from an earlier step is still alive and also publishes the **unwrapped** URDF on `/robot_description`. The spawn picks that one, so there is no `gz_ros2_control` plugin | Run `tools/stop_sim.sh` before launching |
| 13 | `docker compose exec ... pkill -f "gz sim"` exits with 137 | `pkill -f` matches its own command line | Clean up with `tools/stop_sim.sh`; inside a script the pattern cannot match itself |
| 14 | Sensor topics are listed but never carry data | The stock `empty.sdf` world has no `Imu` or `Sensors` system plugin, so sensors register and publish nothing | Use `worlds/rospider_empty.sdf`, which includes both (this is the default) |
| 15 | gz-side rates are fine but ROS-side `/scan` and `/imu` drop tenfold | `ros_gz_bridge` runs everything in one node and the 640×480 point cloud blocks it | Mark the camera entries `lazy: true` so they only flow when subscribed |
| 16 | The Gazebo window opens but the robot is not visible | The default camera is far away and this robot is only ~0.3 m across | Add `<gui>` with `<camera_pose>` to the world |
| 17 | The RTF in the corner reads 1.81% while sensors run at full rate | The GUI figure is instantaneous and swings at startup or on render hiccups | Measure how far `/clock` advances. It was 0.88 here |
| 18 | Isaac Sim dies with `Failed to resolve extension dependencies` (`isaacsim.anim.robot.schema` missing) | `isaacsim[all]` **omits the extension caches**; `extscache` is a separate extra, and without it Kit tries to download extensions at runtime and fails | Install `isaacsim[all,extscache]`. 5.9GB compressed, about 12GB installed |
| 19 | There is no `URDFParseAndImportFile` command (`URDF 명령: []`) | 6.1 dropped the command API in favour of the `URDFImporter` / `URDFImporterConfig` classes | `make_usd.py` uses the new API. Do not copy 5.x examples verbatim |
| 20 | `'NoneType' object has no attribute 'is_homogeneous'` | The articulation view was created before `world.reset()`, so no physics backend attached | Call `world.scene.add(robot)` **before** reset |
| 21 | The conversion succeeds but the stage has no physics APIs and no joints | **The 6.1 converter splits physics into a `Physics` variantSet and defaults to "none"**, so you open an empty shell | Select the `physics` (Newton) variant — `physics_variant` in `config/isaac.yaml` |
| 22 | Traversing prims returns nothing | `open_stage` is asynchronous; traversing before payloads load shows an empty stage | `stage.Load('/')` then call `app.update()` about 20 times |
| 23 | The robot is a dot in the GUI | Same as Gazebo: the default camera is far away | `set_camera_view(eye=[0.7,0.7,0.45], target=[0,0,0.12])` |
| 24 | Commanding a higher speed makes it stand still instead | The stride exceeds leg reach, the official IK returns `Unreachable position`, and the node skips the whole cycle | Clamp with `max_step_mm` (default 120mm). Even 0.5 m/s no longer freezes |
| 25 | Shortening the gait cycle to 1.0 s tipped the robot over (body z = −0.046 m) | Position-controlled joints cannot track the faster trajectory; feet do not land in time | Go back to 1.6 s. Raise the drive gains first if you want it faster |
| 26 | The feet land 25 mm away from the official coordinates | Not a sign problem (`calibrate_signs.py` confirms +1/+1/+1). The link lengths in the official IK differ from the URDF | Fine for walking. Measure the real robot and fix the URDF if you need precise placement |
| 27 | The robot is up in Isaac but nothing moves however much you publish to `/leg_controller/joint_trajectory` | Isaac Sim has no ROS controller like `gz_ros2_control`. Nothing is listening | `tools/isaac_teleop.py` is that bridge: it maps joint names to dof indices and applies an `ArticulationAction` |
| 28 | Unclear whether `rclpy` can be used inside the Isaac container | Isaac 6.1 uses Python 3.12 and so does ROS Jazzy on 24.04. With the venv created `--system-site-packages` it is simply visible | Confirmed working. Containers talk over DDS with `--network host --ipc host` |
| 29 | The gait runs too fast and the feet slip | The gait node sends 50Hz on the **wall clock**; if Isaac runs at a third of real time, the gait is three times faster inside the simulation | Render once every four physics steps (`render_every`). Real-time factor went from 0.33 to 0.6 |
| 30 | The robot walks out of view | The camera is pinned at the origin | Move the camera to the body position every two seconds (`look_at` in `isaac_teleop.py`) |
| 31 | The gait node dies with `publisher's context is invalid` | A node backgrounded inside `docker compose exec` dies with that exec session | Start long-running nodes with `exec -d`. `isaac_sim.sh drive` deliberately stops the gait node when you quit WASD |
| 32 | The official pose in MuJoCo reports a height of −0.04 m and looks collapsed | The root frame `base_footprint` sits at foot level; lowering the body pushes that frame below ground | Measure the body (`base_link`) instead — 0.076 m, matching Isaac's 0.075 m |
| 33 | `import mujoco.viewer` inside a function makes the earlier `mujoco.MjModel` call die with `UnboundLocalError` | The in-function import makes `mujoco` a local name, hiding the module-level import | Bind it to another name: `import mujoco.viewer as mj_viewer` |
| 34 | A second connection to the official IK server times out | `ik_server.py` accepts one connection at a time (listen backlog 1) | Stop the gait node before connecting, or route all queries through the gait node |
| 35 | The real-time factor drops to 0.17 with the MuJoCo viewer (1.00 headless) | The factor was a cumulative average, so the tens of seconds spent opening the window and initialising GL stayed in it forever | Measure per interval. It was actually 1.00. The viewer is also capped at 60Hz |
| 36 | After walking a while the robot looks like it floats over a black void | A MuJoCo plane collides infinitely but is only **drawn up to its size**. Past the default 5 m there is no floor to draw | Raise `floor_size` in `config/mujoco.yaml` (now 25 m) |
| 37 | Sensor `frame_id`s come out as `rospider/base_footprint/lidar`, unusable by RViz, rf2o and the EKF | That is the name gz assigns; no such frame exists in TF | Add `<gz_frame_id>lidar_frame</gz_frame_id>` to the sensor so it matches the URDF link |
| 38 | rf2o inflates travelled distance 8× and its velocity spikes to ±2.4 m/s | The scan mixes in returns off the robot itself (fixed distance) and invalid beams | Put the real `laser_filters` chain (0.2–15 m plus the angle crop) in front. The error dropped to +1.5% |
| 39 | The scan keeps reporting a 0.20 m minimum although the config says 0.35 | **Two** gz servers were running; the old one kept publishing the old model | Kill them all first using the `[g]z sim` pattern — plain `pkill -f "gz sim"` also kills the shell running it |
| 40 | `ekf_node` runs but there is no `/odom` | robot_localization publishes `odometry/filtered` by default | Remap `('odometry/filtered', 'odom')` as the official launch does |
| 41 | In an empty world rf2o only repeats `Eigensolver couldn't find a solution` | Nothing to match against; a single wall is not enough | Use the Nav2 warehouse world, already installed (`nav2_minimal_tb4_sim/worlds/warehouse.sdf`) |
| 42 | The lidar sees the robot's own legs | Beams hit legs and arm within a 0.24 m radius; those points move with the robot, so matching reads "stationary" | Same on the real robot: the official `laser_filters` drops everything below 0.2 m. Use that config as-is |
| 43 | slam_toolbox prints one line and stops; no `/map`, not even a `/scan` subscription | On Jazzy slam_toolbox is a **lifecycle node**. Started as a plain `Node` it stays `unconfigured` and reports nothing | Check with `ros2 lifecycle get /slam_toolbox`, then launch it as a `LifecycleNode` with configure/activate transitions |
| 44 | With the LD19's real minimum range (0.02 m) 204 of 450 beams stop at 2–3 cm, and after filtering nothing valid is left | In simulation the lidar sees **its own housing** (about 3 cm radius); the real sensor does not | Set the minimum to 0.05 m. gz treats it as a near clipping plane, so only the housing disappears and the legs stay |
| 45 | It is tempting to tune sensor values until things work (more beams, etc.) | Values that only work in simulation are wrong the moment they move to the real robot | Find the real specification first. Here, doing that improved the error from 29% to 1.5% — the official filter settings existed for a reason |
| 46 | After moving to 22.04/Humble the sim freezes the moment the robot spawns (CPU 100%) | **It is not frozen — the physics solver is grinding.** Collision shapes are the original meshes (1.58M triangles), so contact resolution explodes | `tools/make_sim_urdf.py` replaces collisions with foot spheres. Real-time factor 0.003 → 0.99 |
| 47 | On Fortress even the bare world does not advance sim time | `<physics type="ignored">` is a Harmonic value | Use `type="ode"` |
| 48 | Fortress sensors die with `Couldn't open X display` | An SSH session has an empty `DISPLAY`, and Fortress sensor rendering needs X | Set `DISPLAY=${DISPLAY:-:0}` in compose |
| 49 | The server stalls after an EGL dri2 failure | `<render_engine>ogre2</render_engine>`; even the stock Fortress worlds use `ogre` | Switch to `ogre` |
| 50 | Adding the collision simplifier breaks launch with `executed command showed stderr output` | `Command()` treats a single stderr line as failure (same trap as #11) | Put progress messages behind `--verbose`; stay silent by default |
| 51 | `pip install isaacsim==5.1.0` cannot find the version | Isaac 5.1 is **Python 3.11** only. 22.04 ships 3.10 | Build a 3.11 venv from the deadsnakes PPA (`Dockerfile.isaac`) |
| 52 | Inside Isaac, `import rclpy` loads the 3.10 extension module and dies | The base image (osrf/ros) **entrypoint sources the system ROS**, so the 3.10 rclpy comes first on PYTHONPATH | `--entrypoint /bin/bash` plus the 3.11 Humble rclpy bundled with Isaac (`isaacsim.ros2.bridge/humble`) on `LD_LIBRARY_PATH` |
| 53 | The Isaac lidar has 900 beams, and empty directions look like a wall at 12 m | PhysX lidar depth arrives as (450 horizontal, 2 vertical). No-hit beams are filled with the max range | Use one row and turn the max-range value into infinity |
| 54 | Walking is slow in Isaac and rf2o velocities spike several-fold | `/clock` was counted as `steps × dt`. A rendered step advances physics several times | Use `world.current_time` |
| 55 | Every Isaac lidar beam reads 0.05 m (the minimum) | The ray origin is **inside the convex hull** of the lidar housing and body | Disable every collision except feet (`end_*`) and fingers. This matches Gazebo and MuJoCo |
| 56 | Joint gains passed to `make_usd.py` have no effect | The 5.1 importer hard-codes acceleration drives with stiffness 625 and damping 0. USD angular gains are also **per degree** | Override with DriveAPI at run time; multiply rad-based values by π/180 |
| 57 | In Isaac the robot falls on its side 2 s after it starts walking | The URDF leg torque limit is 1 N·m. The real HX-35H is 35 kg·cm ≈ 3.43 N·m | Set leg `maxForce` to the real value (`isaac.yaml` `leg_max_force`) |
| 58 | The Isaac robot turns under a straight command (125° in 15 s) | Full-link convex hulls catch the ground; front leg joints were pushed more than 1 rad off their commands | Same fix as 55. It now walks straight (y error within 5 mm) |
| 59 | I spent a long time suspecting the scan orientation because the EKF "went the wrong way" | It was not the estimator — **the robot really was turning**. The log printed distance only, not direction | Before doubting the estimate, log the ground-truth x, y and yaw |
| 60 | Disabling collisions on instanced prims dies with `Iterator points to expired instance proxy` | You cannot edit inside an instance, and de-instancing while iterating removes the proxy being visited | Collect paths first → `SetInstanceable(False)` → edit by path |
| 61 | Isaac gripper fingers spin freely | The 5.1 importer adds the mimic API but **leaves the reference joint empty** and the limits at ±inf | Filling them in revives the mimic (the importer's gearing signs are right, PhysX: q + gearing·q_ref = 0). Here we remove the mimic, as Gazebo does, and drive all six directly |
| 62 | The Isaac arm sags 0.2 rad toward the side it leans | It is gravity, but the effective stiffness is about 1/60 of the setting. Legs hold with the same setting. Cause unknown | Raise the arm stiffness 10× only (`isaac.yaml` `drive.arm`) |
| 63 | Moving the Isaac arm shoves the robot, or flings and flips it by metres | The bridge jumped straight to the trajectory's last point (ignoring `time_from_start`) | Interpolate linearly over `time_from_start`, as Gazebo's trajectory controller does. I wasted time blaming the mimic joints first |
| 64 | MuJoCo `/joint_states` carries no joints (legs don't move in RViz) | `model.jnt_type[j]` is a numpy int; comparing it with the MuJoCo enum via `in`/`==` is always false | Compare as `int()`. Found while reviewing code for the style rules |
| 65 | If Isaac is started first and `gait_node` much later, the robot tilts and barely walks (6 cm instead of 1 m) | Isaac stands in the MuJoCo pose (body 0.062 m); the gait node's first command (0.04 s long) drops it to the gait pose (−0.041 m), **10 cm in one go** | For now start `gait_node` first, then Isaac (the pose is set while it settles). The real fix is for the gait node to send its first command over a few seconds — also needed to protect the real servos (not yet done) |
| 66 | In the Gazebo room world the blocks creep 4 cm a minute and one end floats 6 mm | DetachableJoint starts **attached** on load. The three blocks are welded to the wrist and dragged with the robot (which also hangs 5.6 mm up on them) | Send detach 3 s and 8 s after spawn. A single send right after spawn is lost because the plugin has not subscribed yet |
| 67 | A 3-layer stack is right to 0.1 mm in height but drifts 15 mm per layer | The shoulder height omitted the body height (0.065 m), so the hand closed **6.5 cm above** the block. The grasp assist attached it at that gap, so height matched by accident, and the lever swung whenever the tip angle changed | Add `base_height`. With a grasp assist, "it was picked" proves nothing — measure finger and block positions separately |
| 68 | Something between the fingers presses the block into the table | Foot spheres were added to links starting with `end_`, which also caught `end_effector_link` (between the fingers) | Select the six foot links by exact name |
| 69 | The real-time factor drops to 0.02 while holding a block | Original finger mesh collisions (5k triangles per outer finger). A convex hull is still a mesh (0.007, worse); an axis-aligned box inflated the tilted fingers | One **oriented bounding box (OBB)** per finger — real-time factor stays above 0.77 |
| 70 | Placing on the base block shoves the base 4 cm | The fingertips reach 31 mm below the tool point, so gripping the block centre puts them 20 mm below the block bottom, hitting the base | **Grip near the fingertips** (`grasp_height` 0.024 m). For stacking the gripper must not reach below the block bottom |
| 71 | In the stacking view the robot's legs are missing — the body is sunk into the tabletop | The table was a **solid box** and the robot was teleported into it (x 1.28). With collision only on the foot spheres, body and legs passed straight through. That day's stacking result (3 layers, xy 6 mm) was all in this state | Table = top + 4 legs, robot on the floor in front of it, collision on every robot link (72). **Check "did anything overlap?" before "is the result good?"** |
| 72 | Giving each link one box to stop overlaps makes the shapes unlike the original | A box is too coarse; the shin box touched the floor together with the foot | **Keep the original mesh and only reduce triangles** (fast-simplification): 1.04M → 72k. Real-time factor 0.9–1.0 standing and walking; walk 0.764 m (0.754 m with foot spheres) |
| 73 | Asked for 2% of the triangles, but the body stops at 180k → 17k | The CAD mesh is many separate pieces (screws, holes), and the simplifier keeps their borders. Raising aggressiveness does not help | Use it as is. 72k in total still runs in real time |
| 74 | Standing in front of the table drops the real-time factor to 0.025 | The front-leg roots reach 0.214 m, above the tabletop underside (0.205 m), so they wedged into it. I had measured heights at **link origins** (0.199 m) | Measure the **actual top of the collision mesh**. Underside raised to 0.230 m (top 0.245 m) |
| 75 | After teleporting in front of the table the robot hangs at z 0.12 and the arm cannot pick | At the teleport height 0.12 m (6 cm above standing) the front legs end up inside the tabletop and wedge | Teleport near standing height (0.065 m). Long term: walk there |
| 76 | The layer-3 block goes down tilted and falls (even with grip angle = place angle) | A tilted gripper (163°) closing on a flat block **rotates the block into its jaws**; it is then carried and placed at that tilt | Do not grip tilted. Use vertical (180°) grasps only |
| 77 | On the table, layer 3 cannot be gripped vertically | The arm is short (joint limit ±2.09 rad, tool 82 mm): a vertical grasp only works **down to 2.5 cm below the shoulder**. For the front legs to fit under, the top must be ≥ 0.245 m, which gives layer 1 180°, layer 2 174°, layer 3 163°. Lowering the body lowers the legs too, so the relation is unchanged | Two layers on the table. On the floor between the front legs, lowering the body 3 cm makes layers 1–3 vertical (computed) — not yet tested |
| 78 | After a host restart the robot stands in the spawn pose (body z 0.06) and every measured foot/finger position is wrong | The IK server container (`rospider-ik`) is down, so the gait node cannot produce the official default pose (`gait.log`: "cannot connect to the IK server") | `docker start rospider-ik`. Before measuring anything, check the robot z is −0.048 |
| 79 | Closed fingers sink 5 mm into the block | Fingers decimated to 2% have holes in their surface (closed edges 83–89%) | Keep meshes with ≤ 6000 triangles (fingers, wrist etc., 9 meshes) as the original |
| 80 | Without the grasp assist, friction alone cannot lift the block | A limit of the position-controlled gripper in Gazebo. Commanding far (−0.62) also keeps the tip joints turning after the inner joints stop, tilting the pads 11° (impossible with the real parallel linkage) | Close just past contact (contact −0.22, command −0.25). Attach the assist **only when the fingers are stopped by the block** (grip check: inner joints short of the command by > 0.01 rad — on the real robot, servo position readback) |
| 81 | The "pad gap" is wrong; at release −0.28 the block is not released | Distances between link origins (TF) were taken as finger surfaces. Surface gap is 34 mm at 0.0 (not 41) and 20 mm at −0.28 (not 30 — still holding a 25 mm block). Fingertips are 21–23 mm below the tool point, not 31 (corrects row 70) | Measure the collision surfaces by forward kinematics with `tools/gripper_geometry.py`. Open +0.2 (44 mm), close −0.25, release −0.10 (31 mm), `grasp_height` 0.019 |
| 82 | During stacking the arm stalls and the robot turns 10° | The supply piles were beside the body (y ±0.12); the front femurs and hips sit 64–137 mm above the floor there. The wrist, 58 mm above the block, caught on the leg | **Work stance** — spread the front legs out and back (gait node stance change, one leg at a time). Tower and piles go in the crescent in front of the body (x 0.14–0.22 m), chosen by a layout search |
| 83 | The three blocks of a layer do not fit in the vertical-grasp ring (0.081–0.156 m from the shoulder) | With the tower square to the robot, one layer spans 8 cm in distance from the shoulder | **Rotate the tower 45°** — the span shrinks by 0.7 |
| 84 | Blocks cannot be placed touching a neighbour | The fingers stick out 11 mm beside the block | Only the first block of a layer goes straight to its place; the others go 20 mm away and are **pushed with the fully closed gripper** |
| 85 | Real-time factor 0.03 during grip and release; fails with "gripped nothing" | Contact between the original finger meshes and an **unattached** block is expensive (an attached block is part of the robot and skips self-collision, so it is fast). Waiting by wall clock closed the gripper before the arm arrived | Wait on the **sim clock** (`use_sim_time`). Bullet collision made everything slower (0.1); a finger mass floor and `maxContacts` had no effect. With the GUI on it drops to 0.007 — stack headless and attach a GUI client (`ign gazebo -g`) afterwards |
| 86 | Blocks land 6–10 mm off, always the same way | The analytic arm IK ignores small URDF offsets (joint5 2.8 mm sideways, joint4 tilted 0.83°), so the tool point was off by up to 5.2 mm | Newton-correct the analytic solution against forward kinematics taken straight from the URDF (`forward_exact`) → first block 0.4 mm |
| 87 | A released block sometimes rides back up with the arm | With a 15 mm gap the gripper could only open a little (−0.16), so one finger stayed against the block and pinched it against the neighbour | 20 mm gap, release −0.10 (3.1 mm each side) |
| 88 | The kill command kills its own shell (exit 137/143) | The `pgrep -f`/`awk` pattern matches the `bash -c` command line itself | Write patterns as `[g]ait_node` and do not put that name (file names included) in the same command line |
| 89 | Gazebo does not answer "request world names" for 18 minutes | The restart script did not stop `parameter_bridge`; 7 had piled up | Add `parameter_bridge` to the stop list |
| 90 | The camera topic arrives at 15 Hz but the image is one flat grey and depth is 0% | The ogre(1) sensor renderer drew an **empty scene** — 178 is Gazebo's background colour 0.7. The check tool only counted messages | Use ogre2 as the sensor renderer (works in a container with the GPU attached). `gz_check.py` now also checks the image is not one colour |
| 91 | The arm camera cannot view the work area from beyond 0.3 m | The camera sits on link4; within the joint limits the work area is at most 0.29 m away. The real depth camera cannot measure closer than 0.3 m | Locate blocks in the work area from the **colour image + known block height** (depth is unusable there) |
| 92 | At a 0.25 rad/s turn command the robot seems to turn backwards | **Measurement error** — over 15 s it turned more than 3 rad and the start/end yaw difference wrapped at ±π | Unwrap yaw every 0.5 s. Actual: 0.25 → 0.249 rad/s |
| 93 | SLAM while turning in place gives doubled walls and a rotated room | Heading estimation is wrong while turning: **/odom 128–145%, raw gyro integral 143%, rf2o 70%** of ground truth. The gyro has no noise or bias configured | **Unresolved.** Keep the old map (made while driving around). Next: compare gyro rate with true angular rate sample by sample |
| 94 | SLAM while turning in place gives multiple overlaid maps (cause 1 of #93) | The gz IMU emits one instantaneous 50 Hz sample, phase-locked to the 50 Hz gait — gyro integral 141 % | gz IMU at 250 Hz + `imu_lowpass_node` (5-sample mean → 50 Hz). Integral 99 % |
| 95 | (cause 2 of #93) /odom moves 1.3 m during a 40 s in-place turn | rf2o reports 20.8±48 cm/s forward while turning and the EKF trusts that vx. The lidar is 10 cm ahead of the turning centre and rf2o has no lateral velocity | **Leg odometry** (`/odom_gait`) + `ekf_legged.yaml` (vx/vy from legs, only yaw rates for rotation). Fake travel 0 cm, sideways 5 → 88 % |
| 96 | Nav2 stops 10–15 cm short of the goal and loops recoveries (fails after 392 s) | DWB `xy_goal_tolerance` 0.15 > goal checker 0.1 and `trans_stopped_velocity` 0.25 (5× top speed) lock `RotateToGoal` into rotate-only | `nav2_legged.yaml` (0.07 and 0.02, aligned turn/accel limits). Succeeds in 82–86 s, 3 cm error |
| 97 | With lidar noise added, Nav2 cannot plan from the start (fails in 30 s) | Leg returns (~0.15 m) occasionally pass the 0.2 m filter with σ 2 cm noise and mark obstacles **inside the footprint**, which raytracing cannot clear. The real LD19 has the same noise | Costmap `obstacle_min_range` 0.3 m (`nav2_legged.yaml`) |
| 98 | IMU and odometry get worse with every rerun (yaw +24° in 30 s standing) | `kill -9` on `ros2 launch` leaves its child nodes. Eleven leftover `imu_lowpass_node`s subscribed to the new sim's `/imu_sim` and **all** published `/imu_corrected`; after a code change they subtracted different biases | Put every child node of the launch in the restart script's kill list; check `ps -eo args \| grep -c '[i]mu_lowpass'` is 1. Writing the kill pattern text on the same command line kills your own shell (137) — use a script file |
| 99 | A map made by walking overlays copies of the room rotated 15–20° (/odom yaw +21° after 5 min) | Nothing removed the sim gyro bias (~0.0006 rad/s). On the real robot `imu_calib` `apply_calib` averages 100 still samples at start-up and subtracts them — only the sim lacked that step | `imu_lowpass_node` captures the bias when still (100 samples within 0.004 rad/s). A fixed start-up time window catches the spawn wobble and gets a 10× bias |
| 100 | Odometry is good but the SLAM map is worse (walls doubled by 10–30 cm, pose error 0.3 m) | In a symmetric square room the scan matcher scores wrong poses highly. Cutting the lidar range to 3 m leaves too few features and is worse | Check odometry against truth first (`odom_check.py`); if good, map with `use_scan_matching:=false`. Score maps with `map_check.py` (exp-0011 §6) |
| 101 | Pushed Jenga blocks rotate 5–8°; link-distance probes show no contact | joint5 was held at its start value during the push, so the **gripper turned with the shoulder** (joint1 moved 6.7° over 26 mm). The pushing parts were the outer links (`l_out`, `r_out`), not the pads | Counter-rotate the wrist every step (`hold_yaw`). To see contacts, put a `contact` sensor on the block — Fortress ignores `<topic>` and publishes `/world/<w>/model/<m>/link/<l>/sensor/<s>/contact`; with DART, normals and forces are empty |
| 102 | A pushed block slides **along world −x** instead of the push direction (−140°), 11 mm along its long axis | Gazebo (DART) friction is a **pyramid aligned with world x/y**, not a cone. A diagonal push saturates x first, so the block moves along x. A tower rotated 45° is the worst case | `<fdir1>1 0 0</fdir1>` on the block collision aligns the pyramid with the block's long axis. Real friction is isotropic, so this is only right for pushes along block axes |
| 103 | From layer 2 up, the third block tips off (z −10 mm) | The fingers stick out 11.4 mm, so the pre-push gap is 20 mm; the block centre lands at 25.5 + 20 = 45.5 mm, beyond the lower layer's end (37.5 mm). Layer 1 hid it because the floor supports it | Grip near the end (31 mm from centre), place it next to the neighbour but shifted 16 mm along its long axis (fingers beyond the neighbour's end), then push the end face with the closed gripper (24.7 mm wide) |
| 104 | The sim robot weighs half the real one (1.66 kg), yet leg mass is counted twice | In the official URDF, `leg_center_*` (an invisible link) holds the three leg links again (70.7 g) and `end_*` (foot) holds the shin again at the same place (32.3 g), 0.62 kg in total. Conversely the CAD link masses leave out the servos (52 g) | `tools/hardware.py` removes the duplicates and puts each servo at its place in the mesh; servo positions from `tools/servo_locate.py` (exp-0012) |
| 105 | The sim slows down 30–50× whenever a finger touches a block (250 contacts per pair) | Contact between the original finger meshes (5k triangles). dartsim passes every mesh as a triangle mesh and returns up to 250 contacts per pair; `max_contacts` is not implemented in Fortress | Replace the collision of the two outer finger links with 16 boxes + 2 cylinders fitted to the original (`tools/finger_boxes.py`, grasp face within 0.23 mm). 4–5 contacts, real-time factor 1.0 (exp-0013) |
| 106 | After switching to shape fingers, the whole body drops 8.5–16 mm at the moment of grasping and recovers at 1 mm/s (every other run) | The official URDF foot links `end_*` hold the shin collision mesh **again at the same place**. Fixed joints merge them into the shin, so every foot has doubled contacts, and the LCP fails when fingers and block join the same solve (1 mm/s = DART's penetration recovery cap) | `make_sim_urdf.py` drops the `end_*` collisions. 4/4 runs without a drop (exp-0013) |
| 107 | When the fingers stall on a block, the whole arm is pressed down 16 mm | The real fingers are a parallelogram and stay upright; the sim drives the finger joints separately with the servo share (0.59 N·m), so they tilt when blocked and wedge the arm down | Give the finger joints a structural effort limit of 5 N·m (`tools/hardware.py` `LINKAGE_EFFORT`) |
| 108 | Walking down stairs the robot turns sideways and stops (30 mm fails while the higher 40 mm passes) | Walking down with open-loop `cmd_vel`, yaw drifted from −6° to −100°. Not a height limit | Hold the heading (`terrain_test.py --heading-gain 1.0`; IMU yaw on the real robot). 30, 40 and 50 mm all pass (exp-0014) |
| 109 | Running two sims at once, one test's launcher killed the other sim, and two tasks overwrote the same layout file so a block was placed 42 cm off | The kill script matched by process name only, and `jenga_task` and scattered Jenga both used `/tmp/jenga_layout.txt` | Isolate the second sim with `IGN_PARTITION` and `ROS_DOMAIN_ID` and skip it by environment when killing. Scattered Jenga keeps the tower pose in its own file |
| 110 | Walking up to a scattered block, the camera cannot find it (only when the robot faces −x) | The robot's shadow covers half the block, which breaks the "bright half of the blob = top face" rule | Judge colour by brightness ratios, and when the size does not fit, align on the edges far from the camera (exp-0015) |
| 111 | In an end-grip move of a block picked off the floor, the block lands 9 cm beside the tower | While the end-grip point was being iterated, the shoulder angle changed and the ±90° wrist fold flipped, so the other end was gripped | Fix the gripper yaw for pick and place first and do not fold the wrist (`arm_pick_node.end_grip`) |
| 112 | AMCL pose goes haywire after every relaunch | The stop script did not kill AMCL, map server or state estimation, so up to 6 AMCL instances published map TF | `show_jenga.sh stop` kills them all. Check with `ros2 node list | sort | uniq -c` |
| 113 | The map pose read from TF freezes for seconds and then jumps | `lookup_transform('map', 'base_footprint', Time())` returns the **latest common time**, i.e. when AMCL last published map→odom | Read map→odom and the latest odom separately and compose them |
| 114 | Body roll and pitch from the IMU come out swapped | The IMU is mounted with yaw −90° on the body (official URDF imu_link) | Undo the mounting yaw before extracting roll and pitch. The madgwick tilt drifts about 0.6° after walking, so measure it from the averaged accelerometer while standing (`scatter_task.accel_tilt`, within 0.05° of truth) |
| 115 | In the work stance, odometry counts only 0.78× the distance | The leg-odometry slip scales (0.68, 0.51) were measured in the default stance only | Switch the scales with the stance — 0.87 and 0.59 for the work stance (`jenga_task.set_work_stance`) |
| 116 | A carried block tilts or drops, and placing it pushes the layer below | The test script's `kill %1` stopped the gazebo launch, so the grasp-assist bridge (`grasp_bridge`) was gone — attach messages were dropped with no receiver and the block was held by finger friction only | Removed `kill %1` from the script. `arm_pick_node.attach()` now fails when nothing receives the message |
| 117 | The robot walks with a block stuck between its legs | It walked into the tower: after a long trip the odom tower position drifted more than 20 cm, the path planner shrank obstacles for narrow gaps including the tower, and visual-servo steps walked without planning. DART pushes an embedded body out at only 1 mm/s, so it stays stuck | Never shrink the 0.40 m tower keep-out. Check the keep-out at every servo step. Re-check the tower from 0.7 m before walking in |
| 118 | Once the tower stands, the red square seen from afar is 20–45 cm and 25° off | The stacked tower hides the far strip of the square | With a tower standing, correct only the position from the tower (wood blob) from afar; use the square only close to the tower |
| 119 | After each self-localized trip the heading at the tower is always +5–9° off | The EKF fused the rf2o yaw rate. rf2o counts −379° of in-place turning as −115 to −196° (the gyro integral is within 0.2°), so the /odom pose turned 14° short per −360° | Disable the rf2o input in `ekf_legged.yaml` and take turning from the gyro only (`imu_lowpass_node` removes the gyro bias while standing). Error per full turn 0.01–0.18° |
| 120 | The last block is never found by the scan, and the run stops | Places where an approach found nothing are remembered and skipped in the scan, but that miss was a real block lost by the far view during the approach — the memory hid it for good | When a block seen once is lost during the approach, walk to where it was last seen and look in the observe pose. If a scan finds nothing, add the candidates near miss spots back |
| 121 | After dropping rf2o, in some sims the heading drifts steadily at −0.09°/s (−144° in 27 min) | `imu_lowpass_node` took the gyro bias only when "the last 100 samples lie within 0.004 rad/s on **all axes**", and in that sim only the x axis kept wobbling with a 0.025 rad/s spread while standing, so the bias was never taken. With rf2o fused this was partly hidden | Take the bias per axis — z is taken right after start, drift under 1.5° in 3 min |
| 122 | The arm camera sometimes returns a one-colour image (218) with all depth −inf — a block in front is "not there", the tower blob is never seen from a diagonal | The sensor sat at the `depth_cam_link` origin, which is **inside** the housing; the mesh sticks out 5.8 mm in front. When the camera's world yaw was 45°±9° (the four diagonals, about 20 % of headings) the front plate was drawn and blocked the view. Not reproduced by a static camera at the same pose, a minimal world, or with shadows off — it is the robot's own mesh | Add a `depth_cam_lens` link just outside the front plate (+7 mm) and mount the sensor there. Image geometry uses that frame too (`block_finder.CAMERA_FRAME`) |
| 123 | A block that was "placed" stays stuck to the hand and blocks the camera while looking for the next one | Only one block's (jenga_7) detach never got from the ROS → GZ bridge to the plugin — the plugin still believed it attached (a re-attach was ignored as "already attached") and the gripper was open. One detach sent straight to GZ (`ign topic -p`) dropped it. Other blocks and other times the bridge delivered fine | Send attach/detach straight to GZ (0.9 s, `sim_services_node`). The same symptom came back on 2026-10-10 (jenga_5), so it now watches the plugin state (`/rospider/<model>/state`, via the bridge) and resends up to 3 times if it did not change (the plugin ignores duplicates) |

---

## Know this before you start

Facts confirmed by opening the official URDF.

| Fact | Consequence |
| --- | --- |
| There is **not a single** `<gazebo>` tag, sensor, or leg `ros2_control` block | Spawning it in Gazebo gives you a model that does nothing. A wrapper is required |
| The official `ros2_control` is `mock_components` for 5 arm joints + 1 gripper joint only | We have to define the 18 leg joints ourselves |
| Total mass is 1.662 kg; the published figure is 3.2 kg ("Product weight, Ultimate Kit") | Not directly comparable. The URDF has **no battery and no controller link**, and the whole leg mass (0.424 kg) is lighter than the 18 leg servos alone (HX-35H, 52 g × 18 = 0.936 kg). Do not present physics results as real performance |
| Leg joint effort limits are 1 N·m; the arm is 1000 N·m | Placeholder values. They need tuning |
| Collision meshes are the visual meshes: 1.58M triangles | Physics is heavy. Simplify if it runs slow |
| Mesh paths are absolute `file://` URIs, not `package://` | MuJoCo cannot read `file://`. It has to be stripped |
| The official gait code `kinematics.so` is an aarch64-only binary | x86 cannot call it directly, but running it in an ARM64 container (qemu) and asking over TCP works — 18,600 solves/s |

---

## Related

- [Setup guide](SETUP.md) — container basics
- [05-simulation](../../../4-메모/05-simulation.md) — why these simulators
- [QUICKSTART.md](../../../../QUICKSTART.md) — quick start
- [ws/src/README.md](../../../../ws/src/README.md) — our packages and their interfaces
- [ws/src/rospider_sim](../../../../ws/src/rospider_sim/README.md) — MuJoCo tools (on hold)
