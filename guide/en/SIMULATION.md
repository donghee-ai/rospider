---
id: guide-simulation-en
title: Bringing Up the Simulation (English)
type: guide
status: draft
updated: 2026-09-20
tags: [simulation, docker, mujoco, gazebo, urdf]
related: [guide-setup-en, guide-simulation-ko, doc-simulation, pkg-sim]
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

### Where the standing pose came from

The official default pose (`DEFAULT_POSE` in `build_in_pose.py`) is given as **foot positions in mm,
not joint angles**. Converting it needs the leg IK, which lives inside the aarch64-only
`kinematics.so` and cannot run on a PC. So we searched for the angles ourselves.

A grid search settled on **femur −0.9 rad, tibia +0.7 rad, coxa 0**: body height 0.064 m with
residual velocity 0. The official standing height is 70 mm, so that is in the right range.
These values and the gains are tunables in `config/mujoco.yaml`. Raise `kp` if it sags, lower it if it shakes.

---

---

## 5. Gazebo (step 3)

In progress.

---

## Pitfalls

Only things actually hit during this work. Add a row when you hit a new one.

| # | Symptom | Cause | Fix |
| --- | --- | --- | --- |
| 1 | `./run.sh` dies immediately on every subcommand with `bash: UID: readonly variable` | `UID` is a read-only bash builtin variable. `export UID=...` fails, and `set -e` kills the whole script | Renamed to `HOST_UID`/`HOST_GID` and updated the build args in `docker-compose.yml` |
| 2 | Image build stops because `libgl1-mesa-glx` cannot be found | That package no longer exists on Ubuntu 24.04 | Replaced with `libgl1 libglx-mesa0` |
| 3 | `pip3 install` stops with `ERROR: Cannot uninstall psutil 5.9.8, RECORD file not found` | 24.04 applies PEP 668: the system Python belongs to apt. pip fails when it tries to overwrite an apt-installed package. `open3d` pulls in `psutil` | Added `--break-system-packages`, moved numpy/scipy/opencv/yaml to apt, and dropped `open3d` since nothing needs it yet |
| 4 | The build fails near the end with `unable to find user dev: no matching entries in passwd file` | The Ubuntu 24.04 base image already has a user `ubuntu` at UID 1000, so `useradd -u 1000 dev` fails. The `\|\| true` swallowed the error, so it only surfaced at the later `USER dev` step | Delete whoever owns that UID first, and drop the `\|\| true` on `useradd` |
| 5 | `ros2: command not found` inside the container (but it works in a GUI shell) | Ubuntu's default `.bashrc` returns on its first line for non-interactive shells. Sourcing ROS only there means `bash -lc` and `docker compose exec` never see it | Write the same lines to `/etc/profile.d/10-rospider.sh` |
| 6 | The `/tmp/rospider.urdf` you just generated is suddenly gone | `docker compose up -d --force-recreate` resets `/tmp`. Only `/home/dev/ws` is a host mount and survives | Re-run `xacro` after recreating the container. Keep files you care about under `/home/dev/ws` |
| 8 | The conversion runs but prints a leg as the root body (`coxa_LF`) and only 30 bodies | MuJoCo fuses links joined by fixed joints into the world. The whole torso was absorbed into static world geometry, leaving nothing to attach a freejoint to | Inject `<mujoco><compiler fusestatic="false" .../></mujoco>` into the URDF. `make_mjcf.py` does this. Correct output is 52 bodies with `base_footprint` as root |
| 9 | `mj_check.py` fails with `equality 10개, 5개여야 한다` | MuJoCo 3.13 **already** converts URDF `<mimic>` into equality constraints. Adding our own duplicated them | Skip pairs that already exist; only fill in what is missing (older MuJoCo) |
| 10 | Physics runs but the body sits at 0.019 m, flat on the floor | With every joint target at 0 the legs are straight and the robot collapses. A URDF has no "standing pose" | Command the `stance` from `config/mujoco.yaml` (femur −0.9, tibia +0.7). See section 4 |
| 7 | The official `display.launch.py` dies with `KeyError: 'need_compile'` | That launch file requires the `need_compile` environment variable, and unless it is exactly `True` it falls back to the on-robot path `/home/ubuntu/ros2_ws/...`. It also defaults `use_sim_time` to `true`, so TF timestamps stay at 0 without a `/clock`, and `rviz.launch.py` imports `nav2_common`, which is not in its package.xml | Start `robot_state_publisher` + `joint_state_publisher_gui` + `rviz2` directly (section 3) |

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
| The official gait code `kinematics.so` is an aarch64-only binary | The official gait cannot run on a PC. Walking has to be written from scratch |

---

## Related

- [Setup guide](SETUP.md) — container basics
- [05-simulation](../../docs/05-simulation.md) — why these simulators
- [ws/src/rospider_sim](../../ws/src/rospider_sim/README.md) — our simulation package
