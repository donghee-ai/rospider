---
id: guide-setup-en
title: Development Setup Guide (English)
type: guide
status: active
updated: 2026-10-13
tags: [setup, docker, ros]
related: [guide-setup-ko, guide-simulation-en, doc-simulation, ref-repositories]
---

# ROSpider Development Setup Guide (English)

> 한국어판: [docs/2-우리가한것/실행방법/ko/SETUP.md](../ko/SETUP.md)
> Both documents must stay in sync. Do not edit only one side.

How to bring the ROSpider hexapod into simulation and reproduce the Jenga
stacking pipeline. **Everything here works without the physical robot.**

---

## 0. Prerequisites

### Host requirements

| Item | Minimum | Recommended |
| --- | --- | --- |
| OS | Ubuntu 22.04 | Ubuntu 22.04 |
| RAM | 8 GB | 16 GB or more |
| Disk | 30 GB | 50 GB |
| GPU | not required (software rendering) | NVIDIA RTX |

Windows works via WSL2 + WSLg but GUI performance is poor.
macOS does not render Gazebo properly. Not recommended.

### Install

```bash
sudo apt update
sudo apt install -y docker.io docker-compose-plugin git
sudo usermod -aG docker $USER
# log out and back in
```

With an NVIDIA GPU, also install the container toolkit:

```bash
curl -fsSL https://nvidia.github.io/libnvidia-container/gpgkey \
  | sudo gpg --dearmor -o /usr/share/keyrings/nvidia-container-toolkit-keyring.gpg
curl -s -L https://nvidia.github.io/libnvidia-container/stable/deb/nvidia-container-toolkit.list \
  | sed 's#deb https://#deb [signed-by=/usr/share/keyrings/nvidia-container-toolkit-keyring.gpg] https://#g' \
  | sudo tee /etc/apt/sources.list.d/nvidia-container-toolkit.list
sudo apt update && sudo apt install -y nvidia-container-toolkit
sudo nvidia-ctk runtime configure --runtime=docker
sudo systemctl restart docker
```

Without a GPU, delete the `deploy:` block from `docker-compose.yml`.

---

## 1. Get the sources

```bash
git clone https://github.com/rospider/rospider.git ~/rospider
cd ~/rospider
mkdir -p ws/src
```

Pull the official ROSpider workspace:

```bash
cd ~/rospider/ws
git clone https://github.com/Hiwonder/ROSpider.git hiwonder_rospider
git -C hiwonder_rospider branch -a      # check for an Orin-series branch
cp -r hiwonder_rospider/src/* src/
```

Also grab the research fork for reference:

```bash
cd ~/rospider
git clone https://github.com/connor-marsh/rospider_enigma.git docs/3-사실과출처/rospider_enigma
```

### Check the URDF

```bash
cd ~/rospider/ws
find . -name "*.urdf*" -o -name "*.xacro" | head -50
find . -name "*.stl" -o -name "*.dae" | head -20
ls src/simulations/
```

**If there is no URDF, stop here and request it from Robosage.** The full list of
assets to ask for is in [docs/4-메모/05-simulation.md](../../../4-메모/05-simulation.md).

---

## 2. Build the container

```bash
cd ~/rospider/docker
chmod +x run.sh
./run.sh build          # first time only, 10-20 minutes
./run.sh shell
```

Inside the container:

```bash
source /opt/ros/humble/setup.bash
ros2 --help
```

### Check GUI forwarding

```bash
# inside the container
rviz2
```

If no window appears, run on the host:

```bash
xhost +local:docker
```

---

## 3. Build the workspace

```bash
# inside the container
cd /home/dev/ws
rosdep update
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

Or from the host in one line:

```bash
./run.sh build-ws
```

Our packages are `rospider_interfaces` `rospider_sim_description` `rospider_gazebo` `rospider_isaac` `rospider_locomotion`
`rospider_navigation` `rospider_sim_client` `rospider_bringup` `rospider_perception` `rospider_manipulation` `rospider_task` `rospider_sim`
(list and interfaces in [ws/src/README.md](../../../../ws/src/README.md)). The official IK server used for walking is a separate container —
`./run.sh up` (together with the dev container) or `cd docker && docker compose up -d ik` (container `rospider-ik`).

**The workspace is mounted from the host.** Edit sources with your host editor;
only build and run inside the container. Deleting the container does not delete
your code.

---

## 4. Verify the URDF

```bash
# inside the container
ros2 launch rospider_description display.launch.py
```

The official repo ships `rospider_description/launch/display.launch.py` (see 출처-repositories). By hand:

```bash
xacro src/simulations/rospider_description/urdf/rospider.xacro > /tmp/rospider.urdf
check_urdf /tmp/rospider.urdf
ros2 run robot_state_publisher robot_state_publisher /tmp/rospider.urdf &
ros2 run joint_state_publisher_gui joint_state_publisher_gui &
rviz2
```

In RViz add a RobotModel display and set Fixed Frame to `base_link`. If the 18 leg
joints, the 5 arm joints and the gripper follow the sliders, you are done.

### Sanity-check the inertials

```bash
python3 - <<'EOF'
from urdf_parser_py.urdf import URDF
r = URDF.from_xml_file('/tmp/rospider.urdf')
total = sum(l.inertial.mass for l in r.links if l.inertial)
print(f"links: {len(r.links)}, joints: {len(r.joints)}, total mass: {total:.3f} kg")
for l in r.links:
    if l.inertial and l.inertial.mass <= 0:
        print("  [!] non-positive mass:", l.name)
EOF
```

If the total is far from the measured 3.2 kg, the simulation will blow up.
Confirm with Robosage.

---

## 5. Gazebo

Our simulation starts in one line: `ros2 launch rospider_bringup sim.launch.py gui:=true`
([QUICKSTART.md](../../../../QUICKSTART.md), [SIMULATION.md](SIMULATION.md)). Below is a basic check that spawns into an empty world by hand.

```bash
# inside the container
ros2 launch ros_gz_sim gz_sim.launch.py gz_args:="empty.sdf"
```

Spawn the model:

```bash
ros2 run ros_gz_sim create -topic robot_description -z 0.2
```

### Known pitfalls

| Symptom | Fix |
| --- | --- |
| Arm sags under gravity | add `position_proportional_gain` in `*.ros2_control.xacro` |
| Gripper fingers wobble | add `<dynamics damping friction>` to mimic joints |
| `move_group` crashes at start | make `joint_limits.yaml` values floats, not ints |
| Octomap receives no camera data | add a static TF bridge in the launch file |

---

## 6. MoveIt2 configuration

Do not generate a new one. The official repo already has `src/simulations/robot_moveit_config`;
we use `ws/src/rospider_moveit_config`, moved from it and fixed (what and why are in its README).

```bash
# inside the container (start a sim backend first)
ros2 launch rospider_moveit_config move_group.launch.py
ros2 run rospider_moveit_config moveit_check.py --count 10
```

Open `rospider_moveit_config` with `ros2 launch moveit_setup_assistant setup_assistant.launch.py`
only when groups or poses need to change.

---

## 7. MuJoCo (optional)

**On hold** (ADR-0007, local decision records).

```bash
# inside the container
python3 - <<'EOF'
import mujoco
m = mujoco.MjModel.from_xml_path('/tmp/rospider.urdf')
print("bodies:", m.nbody, "joints:", m.njnt, "actuators:", m.nu)
EOF
```

`actuators: 0` is expected. **URDF carries no actuator definitions.** Convert to
MJCF and write `<actuator>` by hand.

```bash
python3 - <<'EOF'
import mujoco
m = mujoco.MjModel.from_xml_path('/tmp/rospider.urdf')
mujoco.mj_saveLastXML('/tmp/rospider.mjcf', m)
EOF
```

Then add entries like this to the saved MJCF (use the real joint names):

```xml
<actuator>
  <position name="arm_j1" joint="arm_joint1" kp="50" ctrlrange="-3.14 3.14"/>
  <!-- remaining joints -->
</actuator>
```

Convert DAE meshes to STL or OBJ and fix the paths.

---

## 8. Isaac Sim (optional)

Do not put this in the same container. It needs its own image (`rospider-isaac:humble`, Isaac Sim 6.1 — versions in [실행환경](../../../3-사실과출처/실행환경.md)) and an RTX GPU.

```bash
cd ~/rospider/docker && ./run.sh isaac-build                     # once, 30–60 min
cd ~/rospider && ./ws/src/rospider_isaac/tools/isaac_sim.sh usd  # sim URDF → USD
HEADLESS=1 ./ws/src/rospider_isaac/tools/isaac_sim.sh start
# inside the container (keep Gazebo off)
ros2 launch rospider_bringup sim.launch.py backend:=isaac
```

The joint drive gains (stiffness/damping) live in `rospider_isaac/config/isaac.yaml` — defaults leave the arm floppy or oscillating.
Details in [SIMULATION.md](SIMULATION.md) section 6 and [experiment 0017](../../실험-0017-아이작백엔드계약.md).

---

## 9. Connecting to the real robot (October onward)

Put the robot and your PC on the same network and match `ROS_DOMAIN_ID`.

```bash
export ROS_DOMAIN_ID=42        # same on both sides
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 topic list
```

The stock systemd unit launches every node at boot and keeps the servos powered.
Apply the `sleep`/`wake` service approach from `connor-marsh/rospider_enigma`.

---

---

## 10. Viewing the screen remotely

When you are on SSH and need Gazebo or RViz, **one browser URL** shows the server screen.
Setup and troubleshooting live in [REMOTE.md](REMOTE.md).

```bash
./tools/remote_view.sh start
./tools/novnc.sh start        # open the URL it prints
```

**Do not use `ssh -X`.** GL commands cross the network and Gazebo becomes unusable.

## Troubleshooting

**No GUI from the container**
Run `xhost +local:docker` on the host. If that fails, check that `$DISPLAY` is
passed into the container.

**`colcon build` is killed for memory**
`colcon build --parallel-workers 2`

**Gazebo cannot find the model**
`export GZ_SIM_RESOURCE_PATH=/home/dev/ws/src:$GZ_SIM_RESOURCE_PATH`

**`package://` paths fail to resolve**
Check that the mesh paths match the real package names. They differ per repo.

**Gazebo is unusably slow without a GPU**
Force software rendering with `LIBGL_ALWAYS_SOFTWARE=1`. Slow, but it runs.
