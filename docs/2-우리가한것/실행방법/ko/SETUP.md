---
id: guide-setup-ko
title: 환경 구축 가이드 (한국어)
type: guide
status: active
updated: 2026-10-13
tags: [setup, docker, ros]
related: [guide-setup-en, guide-simulation-ko, doc-simulation, index-onboarding, doc-environment, ref-repositories]
---

# ROSpider 개발 환경 구축 가이드 (한국어)

> English version: [docs/2-우리가한것/실행방법/en/SETUP.md](../en/SETUP.md)
> 두 문서는 내용이 같아야 한다. 한쪽만 고치지 말 것.

ROSpider 헥사포드를 시뮬레이션에 올리고 젠가 적층 파이프라인을 재현하기 위한
환경 구축 절차. **로봇 없이도 여기까지는 전부 따라 할 수 있다.**

---

## 0. 사전 준비

### 호스트 요구사항

| 항목 | 최소 | 권장 |
| --- | --- | --- |
| OS | Ubuntu 22.04 | Ubuntu 22.04 |
| RAM | 8GB | 16GB 이상 |
| 디스크 | 30GB | 50GB |
| GPU | 불필요 (소프트웨어 렌더링) | NVIDIA RTX |

Windows에서는 WSL2 + WSLg로 동작하나 GUI 성능이 떨어진다.
macOS는 Gazebo GUI가 제대로 안 뜬다. 권장하지 않는다.

### 필수 설치

```bash
sudo apt update
sudo apt install -y docker.io docker-compose-plugin git
sudo usermod -aG docker $USER
# 로그아웃 후 다시 로그인
```

NVIDIA GPU를 쓸 경우 추가:

```bash
# nvidia-container-toolkit
curl -fsSL https://nvidia.github.io/libnvidia-container/gpgkey \
  | sudo gpg --dearmor -o /usr/share/keyrings/nvidia-container-toolkit-keyring.gpg
curl -s -L https://nvidia.github.io/libnvidia-container/stable/deb/nvidia-container-toolkit.list \
  | sed 's#deb https://#deb [signed-by=/usr/share/keyrings/nvidia-container-toolkit-keyring.gpg] https://#g' \
  | sudo tee /etc/apt/sources.list.d/nvidia-container-toolkit.list
sudo apt update && sudo apt install -y nvidia-container-toolkit
sudo nvidia-ctk runtime configure --runtime=docker
sudo systemctl restart docker
```

GPU가 없으면 `docker-compose.yml`의 `deploy:` 블록을 지운다.

---

## 1. 저장소 준비

```bash
git clone https://github.com/rospider/rospider.git ~/rospider
cd ~/rospider
mkdir -p ws/src
```

ROSpider 공식 소스를 워크스페이스에 받는다.

```bash
cd ~/rospider/ws
git clone https://github.com/Hiwonder/ROSpider.git hiwonder_rospider
git -C hiwonder_rospider branch -a      # Orin 계열 브랜치 확인
cp -r hiwonder_rospider/src/* src/
```

참고용으로 연구 포크도 받아 둔다.

```bash
cd ~/rospider
git clone https://github.com/connor-marsh/rospider_enigma.git docs/3-사실과출처/rospider_enigma
```

### URDF 확인

```bash
cd ~/rospider/ws
find . -name "*.urdf*" -o -name "*.xacro" | head -50
find . -name "*.stl" -o -name "*.dae" | head -20
ls src/simulations/
```

**URDF가 없으면 여기서 멈추고 로보시지에 요청한다.** 함께 받아야 할 것은
[docs/4-메모/05-simulation.md](../../../4-메모/05-simulation.md) 참조.

---

## 2. 컨테이너 빌드

```bash
cd ~/rospider/docker
chmod +x run.sh
./run.sh build          # 최초 1회, 10~20분
./run.sh shell
```

컨테이너 안에서:

```bash
source /opt/ros/humble/setup.bash
ros2 --help              # 동작 확인
```

### GUI 확인

```bash
# 컨테이너 안에서
rviz2
```

창이 안 뜨면 호스트에서:

```bash
xhost +local:docker
```

---

## 3. 워크스페이스 빌드

```bash
# 컨테이너 안
cd /home/dev/ws
rosdep update
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

호스트에서 한 줄로:

```bash
./run.sh build-ws
```

우리 패키지는 `rospider_interfaces` `rospider_sim_description` `rospider_gazebo` `rospider_isaac` `rospider_locomotion`
`rospider_navigation` `rospider_sim_client` `rospider_bringup` `rospider_perception` `rospider_manipulation` `rospider_task` `rospider_sim`이다
(목록과 인터페이스는 [ws/src/README.md](../../../../ws/src/README.md)). 보행에 쓰는 공식 IK 서버는 별도 컨테이너다 —
`./run.sh up`(개발 컨테이너와 함께) 또는 `cd docker && docker compose up -d ik` (컨테이너 `rospider-ik`).

**워크스페이스는 호스트에 마운트돼 있다.** 소스는 호스트 에디터로 고치고
빌드와 실행만 컨테이너에서 한다. 컨테이너를 지워도 코드는 남는다.

---

## 4. URDF 확인

```bash
# 컨테이너 안
ros2 launch rospider_description display.launch.py
```

공식 저장소에 `rospider_description/launch/display.launch.py`가 있다 (출처-repositories). 손으로 할 때:

```bash
xacro src/simulations/rospider_description/urdf/rospider.xacro > /tmp/rospider.urdf
check_urdf /tmp/rospider.urdf
ros2 run robot_state_publisher robot_state_publisher /tmp/rospider.urdf &
ros2 run joint_state_publisher_gui joint_state_publisher_gui &
rviz2
```

RViz에서 RobotModel 디스플레이를 추가하고 Fixed Frame을 `base_link`로 둔다.
관절 슬라이더를 움직였을 때 다리 18개와 팔 5축·그리퍼가 따라 움직이면 성공이다.

### 관성값 검증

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

합계가 실측 3.2kg과 크게 다르면 시뮬이 발산한다. 로보시지에 확인할 것.

---

## 5. Gazebo

우리 시뮬은 한 줄로 띄운다: `ros2 launch rospider_bringup sim.launch.py gui:=true`
([QUICKSTART.md](../../../../QUICKSTART.md), [SIMULATION.md](SIMULATION.md)). 아래는 빈 월드에 직접 스폰해 보는 기본 확인이다.

```bash
# 컨테이너 안
ros2 launch ros_gz_sim gz_sim.launch.py gz_args:="empty.sdf"
```

모델 스폰:

```bash
ros2 run ros_gz_sim create -topic robot_description -z 0.2
```

### 알려진 함정

| 증상 | 고칠 곳 |
| --- | --- |
| 팔이 중력에 처짐 | `*.ros2_control.xacro`에 `position_proportional_gain` 추가 |
| 그리퍼 손가락이 흐물거림 | mimic 관절에 `<dynamics damping friction>` 추가 |
| `move_group` 크래시 | `joint_limits.yaml`의 값을 정수 대신 실수로 |
| Octomap이 카메라를 못 받음 | launch에 static TF bridge 추가 |

---

## 6. MoveIt2 설정

새로 만들지 않는다. 공식 저장소에 `src/simulations/robot_moveit_config`가 이미 있고,
우리는 그것을 옮기며 고친 `ws/src/rospider_moveit_config`를 쓴다 (무엇을 왜 고쳤는지는 그 README).

```bash
# 컨테이너 안 (시뮬 백엔드를 먼저 띄운다)
ros2 launch rospider_moveit_config move_group.launch.py
ros2 run rospider_moveit_config moveit_check.py --count 10
```

그룹이나 자세를 다시 잡아야 할 때만 `ros2 launch moveit_setup_assistant setup_assistant.launch.py`로
`rospider_moveit_config`를 연다.

---

## 7. MuJoCo (선택)

**보류** (ADR-0007, 로컬 결정기록).

```bash
# 컨테이너 안
python3 - <<'EOF'
import mujoco
m = mujoco.MjModel.from_xml_path('/tmp/rospider.urdf')
print("bodies:", m.nbody, "joints:", m.njnt, "actuators:", m.nu)
EOF
```

`actuators: 0`이 나오는 것이 정상이다. **URDF에는 액추에이터 정의가 없다.**
MJCF로 변환한 뒤 `<actuator>`를 직접 작성해야 한다.

```bash
python3 - <<'EOF'
import mujoco
m = mujoco.MjModel.from_xml_path('/tmp/rospider.urdf')
mujoco.mj_saveLastXML('/tmp/rospider.mjcf', m)
EOF
```

저장된 MJCF에 아래 형태로 추가한다 (관절 이름은 실제 값으로).

```xml
<actuator>
  <position name="arm_j1" joint="arm_joint1" kp="50" ctrlrange="-3.14 3.14"/>
  <!-- ... 나머지 관절 ... -->
</actuator>
```

메시가 DAE면 STL 또는 OBJ로 변환하고 경로를 고친다.

---

## 8. Isaac Sim (선택)

같은 컨테이너에 넣지 않는다. 별도 이미지(`rospider-isaac:humble`, Isaac Sim 6.1 — 판은 [실행환경](../../../3-사실과출처/실행환경.md))와 RTX GPU가 필요하다.

```bash
cd ~/rospider/docker && ./run.sh isaac-build                     # 한 번, 30~60분
cd ~/rospider && ./ws/src/rospider_isaac/tools/isaac_sim.sh usd  # 시뮬 URDF → USD
HEADLESS=1 ./ws/src/rospider_isaac/tools/isaac_sim.sh start
# 컨테이너 안 (Gazebo는 꺼 둔다)
ros2 launch rospider_bringup sim.launch.py backend:=isaac
```

관절 드라이브 게인(stiffness/damping)은 `rospider_isaac/config/isaac.yaml`에 있다. 기본값이면 팔이 흐느적거리거나 발진한다.
자세한 것은 [SIMULATION.md](SIMULATION.md) 6절과 [실험-0017](../../실험-0017-아이작백엔드계약.md).

---

## 9. 실기체 연결 (10월 이후)

로봇과 개발 PC를 같은 네트워크에 두고 `ROS_DOMAIN_ID`를 맞춘다.

```bash
export ROS_DOMAIN_ID=42        # 양쪽 동일하게
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 topic list
```

로봇 쪽 기본 systemd는 부팅 시 전체 노드를 띄워 서보가 계속 켜진다.
`connor-marsh/rospider_enigma`의 `sleep`/`wake` 서비스 방식을 적용할 것.

---

---

## 10. 원격에서 화면 보기

SSH로 들어와 Gazebo·RViz를 봐야 하면 **브라우저 주소 하나**로 서버 화면을 그대로 볼 수 있다.
설정과 문제 해결은 [REMOTE.md](REMOTE.md)에 따로 정리했다.

```bash
./tools/remote_view.sh start
./tools/novnc.sh start        # 안내되는 주소를 브라우저에서 연다
```

**`ssh -X`는 쓰지 말 것.** GL 명령이 네트워크를 타서 Gazebo는 사실상 못 쓴다.

## 문제 해결

**컨테이너에서 GUI가 안 뜬다**
호스트에서 `xhost +local:docker`. 그래도 안 되면 `echo $DISPLAY`가
컨테이너에 전달됐는지 확인.

**`colcon build`가 메모리 부족으로 죽는다**
`colcon build --parallel-workers 2`

**Gazebo가 모델을 못 찾는다**
`export GZ_SIM_RESOURCE_PATH=/home/dev/ws/src:$GZ_SIM_RESOURCE_PATH`

**`package://` 경로 해석 실패**
메시 경로가 실제 패키지명과 맞는지 확인. 저장소마다 다르다.

**GPU 없이 Gazebo가 너무 느리다**
`LIBGL_ALWAYS_SOFTWARE=1`로 소프트웨어 렌더링 강제. 느리지만 뜬다.
