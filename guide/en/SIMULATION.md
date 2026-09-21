---
id: guide-simulation-en
title: Bringing Up the Simulation (English)
type: guide
status: draft
updated: 2026-09-21
tags: [simulation, docker, mujoco, gazebo, isaac-sim, teleop, urdf]
related: [guide-setup-en, guide-simulation-ko, guide-remote-en, doc-simulation, pkg-sim]
---

# Bringing Up the ROSpider Simulation (English)

> 한국어판: [guide/ko/SIMULATION.md](../ko/SIMULATION.md)
> Both documents must stay in sync. Do not edit only one side.

**How to run ROSpider on a PC without the robot.** Build the dev container, check the model in
RViz, bring up physics in MuJoCo, then move on to Gazebo.

The order is **RViz → MuJoCo → Gazebo**. Each step needs more setup than the last.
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
git clone <this-repo> ~/rospider
cd ~/rospider/ws
git clone -b Jetson_Nano_ROS2 https://github.com/Hiwonder/ROSpider.git hiwonder_rospider
```

Leave the official repository in `ws/hiwonder_rospider/` and **do not edit it.**
Our own code lives in `ws/src/rospider_sim/`. The official clone is in `.gitignore`, so it never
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
printenv ROS_DISTRO     # must print jazzy (Jazzy has no `ros2 --version`)
python3 -c "import mujoco; print(mujoco.__version__)"
```

**You are done when** it prints `jazzy` and the mujoco version.

The container is ROS 2 Jazzy (Ubuntu 24.04) + Gazebo Harmonic + MoveIt2 + MuJoCo.
Why Jazzy and not Humble is recorded in
[ADR-0005](../../docs/decisions/ADR-0005-jazzy-dev-container.md).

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
질량 합계 1.662 kg  (실측 3.2 kg — docs/02-hardware.md)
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
These values and the gains are tunables in `config/mujoco.yaml`. Raise `kp` if it sags, lower it if it shakes.

---

## 5. Gazebo (step 3)

The official URDF has no `<gazebo>` tags, no sensors and no `ros2_control` for the 18 leg joints.
**The official files stay untouched**; `urdf/rospider_gazebo.urdf.xacro` wraps them and fills the gaps.

- `ros2_control` over 24 joints (18 legs + 5 arm + 1 gripper). The 5 finger joints are state-only
- The `gz_ros2_control` plugin plus `config/ros2_controllers.yaml`
- Three sensors: `gpu_lidar` 10 Hz, `imu` 100 Hz, `rgbd_camera` 15 Hz
- The standing pose is read from the same `config/mujoco.yaml` MuJoCo uses, as initial values

```bash
# inside the container, /home/dev/ws
colcon build --packages-select rospider_sim
source install/setup.bash
ros2 launch rospider_sim gazebo.launch.py
```

Arguments: `gui:=false` (headless), `world:=<path.sdf>`, `z:=0.20` (spawn height), `verbosity:=4`.

![ROSpider spawned in Gazebo](../images/03-gazebo-spawned.png)

### Check it works

```bash
ros2 control list_controllers
python3 src/rospider_sim/tools/gz_check.py 12
```

**You are done when** you see:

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
bash src/rospider_sim/tools/stop_sim.sh
```

Leftover processes break the next run. See pitfall 12.

### Making it walk

The official gait code `kinematics.so` is a **compiled aarch64 binary with no source**. It cannot be
called directly on an x86 PC — but it is not unusable. **Run just that piece in an ARM64 container**
(qemu emulation) and ask it over TCP. The math is light enough: measured **18,600 calls per second**,
which is **62×** what gait control needs (50Hz × 6 legs = 300/s).

```
/cmd_vel ─→ gait_node (x86, trajectory) ─TCP→ ik_server (ARM64, official IK)
                    └─→ /leg_controller/joint_trajectory ─→ Gazebo
```

**1. Start the IK server** (on the host, once)

```bash
cd ~/rospider
docker run -d --name rospider-ik --platform linux/arm64 --network host \
  -v $PWD/ws/hiwonder_rospider/src/driver/kinematics/kinematics:/k:ro \
  -v $PWD/ws/src/rospider_sim/tools:/tools:ro \
  python:3.10-slim python /tools/ik_server.py --kinematics /k
```

**2. Gait node** (inside the container, with Gazebo running)

```bash
ros2 run rospider_sim gait_node --ros-args --params-file src/rospider_sim/config/gait.yaml
ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.2}}'
```

**You are done when** the six legs lift in two alternating groups of three and the body moves forward.
Check the pose with `gz topic -e -t /world/rospider/dynamic_pose/info -n 1`.

Measured (RTX 3090 Ti, default settings):

| Command | Travel in 15 s | Measured speed |
| --- | ---: | ---: |
| 0.2 m/s | 0.279 m | 18.6 mm/s |
| 0.5 m/s | 0.344 m | 22.9 mm/s (stride clamped) |

The real robot is specified at 30-50 mm/s, so this is the same order. It does not track the commanded
speed: the feet slip. The knobs live in `config/gait.yaml`.

**Knobs**

| Value | Default | Raise it | Lower it |
| --- | --- | --- | --- |
| `cycle_seconds` | 1.6 | slower, more stable | faster, but **it fell over at 1.0** (pitfall 25) |
| `max_step_mm` | 120 | longer stride, faster; too long and IK cannot reach | safer but slower |
| `step_length_mm_per_mps` | 700 | bigger stride per command | smaller |

**The official IK and the URDF disagree by 25 mm.** `tools/calibrate_signs.py` shows the signs map
straight through (+1, +1, +1), but the feet land 25 mm further out than the official coordinates ask.
The link lengths inside the official IK differ from the URDF. Walking is fine; precise foot placement
is not.

### Out of scope here

**Rough terrain and balance are not covered.** Flat-ground walking and turning work. Stairs, slopes and
fall recovery are out of scope, as is walking while using the arm.

---

## 6. Isaac Sim (step 4)

Isaac Sim uses a **separate image**: our `rospider-dev:jazzy` with Isaac Sim 6.1 on top, so the OS,
ROS and workspace stay the same. It is 46GB, so it is not the everyday image.

**Isaac Sim 6.x requires Python 3.12**, which is exactly what 24.04 ships, so there is no reason to
split distributions. Up to 5.x it was 3.11, which would have forced 22.04
([ADR-0005](../../docs/decisions/ADR-0005-jazzy-dev-container.md)).

```bash
cd ~/rospider/docker
./run.sh isaac-build     # 30-60 min, needs 40GB of free disk
```

### URDF to USD

```bash
# run from the host: this is a one-shot job, so use docker run
docker run --rm --gpus all --user root \
  -e OMNI_KIT_ACCEPT_EULA=YES -e ACCEPT_EULA=Y \
  -v ~/rospider/ws:/home/dev/ws rospider-isaac:jazzy \
  /opt/isaac-venv/bin/python /home/dev/ws/src/rospider_sim/tools/make_usd.py \
    --urdf /home/dev/ws/build/sim/rospider.urdf \
    --out  /home/dev/ws/build/sim/rospider.usd
```

`build/sim/rospider.usd/` appears as a **directory** (18MB). The 6.1 converter splits geometry,
materials and physics into `payloads/` rather than writing a single file.

### Physics check

```bash
docker run --rm --gpus all --user root \
  -e OMNI_KIT_ACCEPT_EULA=YES -e ACCEPT_EULA=Y \
  -v ~/rospider/ws:/home/dev/ws rospider-isaac:jazzy \
  /opt/isaac-venv/bin/python /home/dev/ws/src/rospider_sim/tools/isaac_check.py \
    /home/dev/ws/build/sim/rospider.usd
```

**You are done when** you see:

```
Physics 변형 ['mujoco', 'none', 'physics', 'physx'] 중 'physics' 선택
articulation 루트: /rospider/Geometry/base_footprint/base_link
관절 29개
2.0초 뒤 몸통 높이 0.179 m
OK
```

29 joints is the same count MuJoCo and Gazebo report. **All three simulators derive the same joint
set from the same URDF.**

The body height differs from MuJoCo's 0.064 m because **the reference link differs**: MuJoCo measures
`base_footprint` (at the feet), Isaac measures the articulation root `base_link` (the torso).
Match the reference link before comparing numbers.

### Looking at it

```bash
docker run -d --name rospider-isaac-gui --gpus all --user root \
  -e PYTHONUNBUFFERED=1 -e OMNI_KIT_ACCEPT_EULA=YES -e ACCEPT_EULA=Y -e DISPLAY=:0 \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw -v ~/rospider/ws:/home/dev/ws \
  rospider-isaac:jazzy /opt/isaac-venv/bin/python \
  /home/dev/ws/src/rospider_sim/tools/isaac_check.py \
  /home/dev/ws/build/sim/rospider.usd --gui --hold=900
```

![ROSpider in Isaac Sim](../images/04-isaac-usd.png)

The GUI starts far slower than headless: even after the window appears, materials keep loading for
minutes. Watch `docker logs rospider-isaac-gui`.

### Driving it with WASD in Isaac Sim

Gazebo has `gz_ros2_control` to consume joint commands; **Isaac Sim has no such thing.**
`tools/isaac_teleop.py` fills that gap — a thin bridge that takes
`/leg_controller/joint_trajectory` and applies it to the articulation. The gait node and the
official IK are the same ones used with Gazebo. **Only the simulator is swapped.**

```
keyboard (teleop_wasd) ─/cmd_vel→ gait_node ─TCP→ ik_server (ARM64, official IK)
                                     └─/leg_controller/joint_trajectory→ isaac_teleop.py → Isaac
```

One script brings up all three containers. Run it **on the host**.

```bash
cd ~/rospider
./ws/src/rospider_sim/tools/isaac_sim.sh start   # IK server + Isaac window (takes minutes)
./ws/src/rospider_sim/tools/isaac_sim.sh drive   # gait node + WASD. Press keys in this terminal
```

```
W forward   S back   A turn left   D turn right
Q strafe left   E strafe right   space stop   +/- speed   Ctrl+C quit
```

`./ws/src/rospider_sim/tools/isaac_sim.sh stop` shuts it down, `status` shows what is up.
To see the window from elsewhere: [Viewing the server screen remotely](REMOTE.md).

![ROSpider walking in Isaac Sim](../images/05-isaac-wasd.png)

**This means it worked**: the six legs lift in two alternating groups of three and the camera
follows the robot. The container log prints one line every two seconds.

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

**Isaac and Gazebo differ by a factor of ten.** The same gait gives 18.6mm/s in Gazebo and about
180mm/s in Isaac. Foot-ground contact is handled differently — in Gazebo the feet slip a lot.
Which one is closer to the real robot **can only be settled by measuring the real robot.**
The published figure is 30–50mm/s.

**Walking speed follows the real-time factor.** The gait node sends 50Hz on the wall clock, so if
the simulator runs slower, the gait is effectively faster inside the simulation. That is why we
render only once every four physics steps (`render_every` in `config/isaac.yaml`). With 1 the
real-time factor drops to 0.33.

### Driving it with WASD in MuJoCo

MuJoCo does not know about ROS either. Same structure as Isaac: `tools/mj_teleop.py` takes joint
commands and writes them to the actuators. The gait node and the official IK are unchanged —
**only the simulator is swapped again.**

MuJoCo actuator names equal the joint names (that is how `make_mjcf.py` creates them), so the
lookup is by name.

```bash
# window 1 — the simulator (inside the container, needs a display)
MUJOCO_GL=glx python3 src/rospider_sim/tools/mj_teleop.py /tmp/rospider.mjcf

# window 2 — gait + teleop (inside the container). The same two nodes as Gazebo and Isaac
ros2 run rospider_sim gait_node --ros-args --params-file src/rospider_sim/config/gait.yaml &
ros2 run rospider_sim teleop_wasd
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

---

## Know this before you start

Facts confirmed by opening the official URDF.

| Fact | Consequence |
| --- | --- |
| There is **not a single** `<gazebo>` tag, sensor, or leg `ros2_control` block | Spawning it in Gazebo gives you a model that does nothing. A wrapper is required |
| The official `ros2_control` is `mock_components` for 5 arm joints + 1 gripper joint only | We have to define the 18 leg joints ourselves |
| Total mass is 1.66 kg (52% of the measured 3.2 kg) | Do not trust physics results as-is |
| Leg joint effort limits are 1 N·m; the arm is 1000 N·m | Placeholder values. They need tuning |
| Collision meshes are the visual meshes: 1.58M triangles | Physics is heavy. Simplify if it runs slow |
| Mesh paths are absolute `file://` URIs, not `package://` | MuJoCo cannot read `file://`. It has to be stripped |
| The official gait code `kinematics.so` is an aarch64-only binary | x86 cannot call it directly, but running it in an ARM64 container (qemu) and asking over TCP works — 18,600 solves/s |

---

## Related

- [Setup guide](SETUP.md) — container basics
- [05-simulation](../../docs/05-simulation.md) — why these simulators
- [ws/src/rospider_sim](../../ws/src/rospider_sim/README.md) — our simulation package
