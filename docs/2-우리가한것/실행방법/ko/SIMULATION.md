---
id: guide-simulation-ko
title: 시뮬레이션 올리기 (한국어)
type: guide
status: draft
updated: 2026-10-15
tags: [simulation, docker, mujoco, gazebo, isaac-sim, teleop, urdf]
related: [guide-setup-ko, guide-simulation-en, guide-remote-ko, doc-simulation, doc-m0-brief, pkg-sim, exp-0008, issue-0003, exp-0009, exp-0011, issue-0004, exp-0013, exp-0015, doc-environment, doc-urdf-changes, doc-quickstart, issue-0006, exp-0022, exp-0023]
---

# ROSpider 시뮬레이션 올리기 (한국어)

> English version: [docs/2-우리가한것/실행방법/en/SIMULATION.md](../en/SIMULATION.md)
> 두 문서는 내용이 같아야 한다. 한쪽만 고치지 말 것.

빠른 시작은 [QUICKSTART.md](../../../../QUICKSTART.md).

**로봇 없이 PC에서 ROSpider를 돌려 보는 절차.** 도커 컨테이너를 만들고, RViz로 모델을 확인하고,
MuJoCo로 물리를 올리고, 그다음 Gazebo로 간다.

순서는 **RViz → MuJoCo → Gazebo**다. 뒤로 갈수록 준비할 것이 많아진다.
MuJoCo는 지금 **보류**다 (ADR-0007, 로컬 결정기록) — 4절은 건너뛰어도 된다.
각 단계 끝에 "이렇게 보이면 성공"을 적어 뒀다. 거기까지 안 되면 다음으로 넘어가지 말 것.

이 문서는 작업하면서 그때그때 적는다. `status: draft`는 아직 끝까지 검증되지 않았다는 뜻이다.

---

## 0. 준비물

| 항목 | 필요한 것 | 확인 방법 |
| --- | --- | --- |
| OS | Ubuntu 24.04 (호스트) | `lsb_release -a` |
| 도커 | Docker Engine + compose 플러그인 | `docker compose version` |
| 화면 | X 세션 (GUI를 볼 것이므로) | `echo $DISPLAY`가 `:0` 같은 값 |
| 디스크 | 10GB 이상 여유 | `df -h /` |
| GPU | 없어도 된다. 있으면 빠르다 | `nvidia-smi` |

**터미널에서 `DISPLAY`가 비어 있으면** GUI가 안 뜬다. `export DISPLAY=:0`을 먼저 한다.

---

## 1. 소스 받기

```bash
git clone https://github.com/rospider/rospider.git ~/rospider
cd ~/rospider/ws
git clone -b Jetson_Nano_ROS2 https://github.com/Hiwonder/ROSpider.git hiwonder_rospider
```

공식 저장소는 `ws/hiwonder_rospider/`에 그대로 두고 **고치지 않는다.**
우리 코드는 `ws/src/`의 `rospider_*` 패키지로 따로 만든다 (목록은 [ws/src/README.md](../../../../ws/src/README.md)). 공식 저장소는 `.gitignore`에 들어 있어
우리 저장소에 섞여 들어가지 않는다.

공식 저장소에서 쓰는 것은 두 패키지뿐이다.

- `src/simulations/rospider_description` — URDF/xacro와 메시
- `src/simulations/robot_moveit_config` — MoveIt 설정 (2단계에서 쓴다)

---

## 2. 컨테이너 만들기

```bash
cd ~/rospider/docker
./run.sh build          # 최초 1회, 10~20분
./run.sh shell          # 컨테이너 안으로
```

컨테이너 안에서 확인:

```bash
printenv ROS_DISTRO     # humble 이 나와야 한다
ign gazebo --versions   # 6.x (Fortress)
python3 -c "import mujoco; print(mujoco.__version__)"
```

**이렇게 보이면 성공**: `humble`, Gazebo 6.x, mujoco 버전이 찍힌다.

컨테이너는 **Ubuntu 22.04 + ROS 2 Humble + Gazebo Fortress** + MoveIt2 + MuJoCo다 (`rospider-dev:humble`).
실기체·공식 위키와 같은 배포판이다. 한때 24.04 + Jazzy + Harmonic이었다가 되돌렸다
([실험-0003](../../실험-0003-22.04이식.md), ADR-0006 (로컬 결정기록)).
판 목록은 [실행 환경](../../../3-사실과출처/실행환경.md).

---

## 3. RViz로 모델 확인 (1단계)

공식 launch 파일(`display.launch.py` 등)은 **쓰지 않는다.** 이유는 아래 "막힌 곳" 표 7번.
노드를 직접 띄운다.

```bash
# 컨테이너 안, /home/dev/ws
ln -sfn ../hiwonder_rospider/src/simulations/rospider_description src/
colcon build --packages-select rospider_description
source install/setup.bash

xacro src/rospider_description/urdf/rospider.xacro > /tmp/rospider.urdf
check_urdf /tmp/rospider.urdf
```

`check_urdf`가 `Successfully Parsed XML`과 루트 링크 `base_footprint`를 출력하면 URDF는 정상이다.

```bash
ros2 run robot_state_publisher robot_state_publisher /tmp/rospider.urdf &
ros2 run joint_state_publisher_gui joint_state_publisher_gui &
rviz2 -d src/rospider_description/rviz/view.rviz
```

**이렇게 보이면 성공**: RViz에 거미 모양 로봇이 보이고, 슬라이더 창에서 관절을 움직이면
해당 다리·팔만 따라 움직인다.

확인할 것:

- [ ] 메시가 다 붙어 있다 (빨간 글씨가 뜨면 메시 경로 실패)
- [ ] 다리 관절 18개가 각각 움직인다
- [ ] 팔 관절 5개가 움직이고, 그리퍼는 `r_joint` 하나로 손가락 5개가 같이 움직인다
- [ ] 카메라를 돌리는 관절은 **없다** (카메라는 `link4`에 고정)

확인된 결과 (2026-09-20, RTX 3090 Ti):

- `check_urdf` 통과, 메시 41개 전부 해석됨
- `/joint_states`에 관절 29개 — 다리 18 + 팔 5 + 그리퍼 6(`r_joint`와 따라가는 5개)
- RViz가 OpenGL 4.6으로 뜨고 31 fps

![RViz에 올린 ROSpider](../images/01-rviz-model.png)

---

## 4. MuJoCo (2단계)

**보류** (ADR-0007, 로컬 결정기록) — 아래는 보류 전 기록이다. 도구는 `src/rospider_sim/tools/`에 그대로 있다.

URDF를 그대로 MuJoCo에 주면 **로봇이 공중에 매달린 채 아무것도 안 한다.** 네 가지가 빠져 있다.

1. 메시 경로가 `file://`로 시작한다 — MuJoCo는 이 접두를 모른다
2. 액추에이터가 없다 — URDF에는 액추에이터라는 개념 자체가 없다
3. 루트가 월드에 고정된다 — `freejoint`가 없으면 중력을 받지 않는다
4. 바닥과 조명이 없다 — URDF는 로봇만 기술한다

이 네 가지를 채워 MJCF로 바꿔 주는 것이 `make_mjcf.py`다.

```bash
# 컨테이너 안, /home/dev/ws
xacro src/rospider_description/urdf/rospider.xacro > /tmp/rospider.urdf
python3 src/rospider_sim/tools/make_mjcf.py --urdf /tmp/rospider.urdf --out /tmp/rospider.mjcf
```

이렇게 나오면 성공이다.

```
MuJoCo 로드 성공: body 52, joint 29, actuator 0
MJCF 저장: /tmp/rospider.mjcf
  freejoint를 붙인 루트 바디: base_footprint
  액추에이터 24개, mimic equality 5개 (이번에 추가 0개)
```

`actuator 0`은 정상이다. **URDF에는 액추에이터가 없다**는 뜻이고, 그래서 우리가 24개를 붙인다.
루트 바디가 `base_footprint`가 아니라 다리 이름(`coxa_LF` 등)으로 나오면 잘못된 것이다.
아래 막힌 곳 8번을 볼 것.

### 물리가 도는지 확인

```bash
python3 src/rospider_sim/tools/mj_check.py /tmp/rospider.mjcf
```

**이렇게 보이면 성공**:

```
body 52, joint 30, actuator 24, equality 5
질량 합계 1.662 kg  (공시 3.2 kg — docs/3-사실과출처/하드웨어.md)
2.0초 뒤 몸통 높이 0.064 m, 잔여 속도 0.0001, 접촉 54개
OK
```

서 있는 자세를 명령한 뒤 2초를 돌려, 로봇이 주저앉지도 발산하지도 않는지 본다.

### 눈으로 보기

```bash
MUJOCO_GL=glx python3 src/rospider_sim/tools/mj_view.py /tmp/rospider.mjcf
```

6족이 자기 다리로 서 있고 바닥에 그림자가 진다. 마우스로 시점을 돌릴 수 있다.

![MuJoCo에서 서 있는 ROSpider](../images/02-mujoco-standing.png)

### 서 있는 자세는 어디서 왔나

공식 코드의 기본 자세(`build_in_pose.py`의 `DEFAULT_POSE`)는 **관절 각도가 아니라 발끝 좌표(mm)**다.
각도로 바꾸려면 다리 역기구학이 필요한데, 그건 aarch64 전용 바이너리 `kinematics.so` 안에 있어
PC에서 쓸 수 없다. 그래서 각도를 직접 찾았다.

격자 탐색 결과 **femur −0.9 rad, tibia +0.7 rad, coxa 0**에서 몸통 높이 0.064 m로 섰고
잔여 속도가 0이 됐다. 공식 기본 높이는 70 mm이므로 비슷한 값이다.
이 값과 게인은 `rospider_sim/config/mujoco.yaml`의 조절값이다. 주저앉으면 `kp`를 올리고, 떨면 내린다.

---

## 5. Gazebo (3단계)

공식 URDF에는 `<gazebo>` 태그도, 센서도, 다리 18축용 `ros2_control`도 없다.
**공식 파일은 그대로 두고** `rospider_sim_description/urdf/rospider_sim.urdf.xacro`가 감싸서 채운다
(`backend:=gazebo|isaac` — ros2_control 하드웨어 플러그인만 바뀐다).

- `ros2_control` 24축 (다리 18 + 팔 5 + 그리퍼 1). 손가락 5개는 상태만 읽는다
- `gz_ros2_control` 플러그인과 컨트롤러 설정(`rospider_sim_description/config/ros2_controllers.yaml`)
- 센서 3종: `gpu_lidar` 500빔 10 Hz, `imu` 250 Hz (`imu_lowpass_node`가 50 Hz로), `rgbd_camera` 640×400·수평 73.8°·12 Hz
  (사양 출처는 [URDF 수정 기록](../../URDF수정기록.md))
- 서 있는 자세는 `rospider_sim_description/config/stance.yaml` 값을 읽어 초기값으로 넣는다

```bash
# 컨테이너 안, /home/dev/ws
colcon build --symlink-install
source install/setup.bash
ros2 launch rospider_bringup sim.launch.py gui:=true     # 방 월드 + 보행 + 위치 추정
# 시뮬레이터만 (기본 빈 월드): ros2 launch rospider_gazebo gazebo.launch.py
```

`sim.launch.py` 인자: `world:=room|terrain|empty|tb3_house|aws_small_house`(또는 `.sdf` 경로), `gui:=true`,
`mode:=none|odom|slam|nav`(보행만 / +위치 추정 / +SLAM / +AMCL·Nav2), `mapper:=toolbox|cartographer`(SLAM, 기본 toolbox = 공식), `map:=<yaml>`, `x`·`y`·`yaw`(스폰), `backend:=gazebo|isaac`.
`gazebo.launch.py` 인자: `gui`, `world:=<path.sdf>`, `x`·`y`·`z:=0.20`(스폰 높이)·`yaw`, `verbosity:=4`(자세한 로그).
TB3 House는 `x:=-1.0 y:=0.45`에서 스폰한다. AWS Small House는 처음 한 번 `ws/src/rospider_gazebo/tools/fetch_aws_small_house.sh`를 돌린다.

![Gazebo에 스폰된 ROSpider](../images/03-gazebo-spawned.png)

### 되는지 확인

```bash
ros2 control list_controllers
ros2 run rospider_gazebo gz_check 12
ros2 run rospider_bringup contract_check --wait 60   # 백엔드 계약 전체 (토픽·제어기·/sim/* 서비스·TF)
```

**이렇게 보이면 성공** (아래는 예전 출력 예다. `contract_check`는 항목마다 PASS를 찍는다):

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

실시간 계수는 0.88이었다 (RTX 3090 Ti, 10초 동안 시뮬 시간 8.8초).
**화면 구석의 RTF 퍼센트 표시는 믿지 말 것.** 순간값이라 1.81%처럼 찍히기도 한다.
`/clock`이 얼마나 진행했는지로 재는 것이 정확하다.

### 끝낼 때

```bash
bash src/rospider_gazebo/tools/stop_sim.sh
```

남은 프로세스가 다음 실행을 망가뜨린다. 아래 막힌 곳 12번을 볼 것.

### 걷게 하기

공식 보행 코드 `kinematics.so`는 **소스 없이 컴파일된 aarch64 바이너리**다. x86 PC에서 직접은
못 부른다. 그런데 못 쓰는 건 아니다. **ARM64 컨테이너(qemu 에뮬레이션)에서 그것만 돌리고**
TCP로 물어보면 된다. 계산이 가벼워서 에뮬레이션으로도 남는다 — 실측 **초당 18,600회**,
보행 제어에 필요한 양(50Hz × 6다리 = 300회/초)의 **62배**다.

```
/cmd_vel ─→ gait_node (x86) ─TCP→ ik_server (ARM64, 공식 CmdVelGenerator 궤적 + IK)
                    └─→ /leg_controller/joint_trajectory ─→ Gazebo
```

**1. IK 서버 띄우기** (호스트에서, 한 번)

```bash
cd ~/rospider/docker
docker compose up -d ik    # 컨테이너 rospider-ik (ws/src/rospider_locomotion/tools/ik_server.py). ./run.sh up이면 함께 뜬다
```

**2. 보행 노드** (컨테이너 안, Gazebo가 떠 있는 상태에서) — `sim.launch.py`로 띄웠다면 이미 떠 있다

```bash
ros2 run rospider_locomotion gait_node --ros-args --params-file src/rospider_locomotion/config/gait.yaml
ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.04}}'
```

**이렇게 보이면 성공**: 여섯 다리가 셋씩 번갈아 들리고 몸통이 앞으로 나간다.
위치 확인은 `gz topic -e -t /world/rospider/dynamic_pose/info -n 1`.

측정값 (RTX 3090 Ti, 예전 자체 궤적):

| 명령 | 15초 이동 | 실측 속도 |
| --- | ---: | ---: |
| 0.2 m/s | 0.279 m | 18.6 mm/s |
| 0.5 m/s | 0.344 m | 22.9 mm/s (보폭 상한) |

지금은 공식 CmdVelGenerator 궤적을 쓴다 (`gait.yaml`의 `trajectory: official`, [실험-0016](../../실험-0016-공식보행궤적.md)).
명령은 공식 `move_controller.py`처럼 vx 0.12, vy 0.10 m/s, wz 0.6 rad/s에서 자르고, 로봇은 명령의 약 1.9배로 걷는다
(제어기 열린 루프, 실험-0016). 실기체 공시 보행 속도는 30~50 mm/s다. 기본 걷기 명령은 `src/rospider_locomotion/config/walk.yaml`, 보행 조절값은 `gait.yaml`에 있다.

**손대는 값**

| 값 | 기본 | 올리면 | 내리면 |
| --- | --- | --- | --- |
| `max_linear_x` · `max_linear_y` · `max_angular_z` | 0.12 · 0.10 · 0.6 | 더 빠른 명령을 받는다 (공식 값을 넘는다) | 명령을 더 일찍 자른다 |
| `cycle_seconds` | 1.0 (공식 `cmd_period` 기본) | 느리고 안정 | 빨라진다. 예전 자체 궤적에선 1.0에서 넘어졌다 (막힌 곳 25번) |
| `max_step_mm` | 65 (공식 설명서 범위 0~65) | [자체 궤적만] 보폭이 커져 빨라짐. 너무 크면 IK 도달 불가 | 안전하지만 느려짐 |
| `step_length_mm_per_mps` | 700 | [자체 궤적만] 같은 명령에 보폭이 커짐 | 작아짐 |

**공식 IK와 URDF는 25mm 어긋난다.** `tools/calibrate_signs.py`로 맞춰 보면 부호는 그대로
(+1, +1, +1)가 맞지만, 발끝이 공식 좌표보다 25mm 바깥에 떨어진다. 공식 IK가 쓰는 링크 길이와
URDF 치수가 다르다는 뜻이다. 걷는 데는 지장이 없지만, 정밀한 발 위치가 필요해지면 고쳐야 한다.

### 이번 범위 밖

(이 절을 쓸 때 기준이다. 험지는 뒤에 [실험-0010](../../실험-0010-험지보행.md)·[실험-0014](../../실험-0014-계단오르내리기와울퉁불퉁한바닥.md)에서 했다.)
**험지·균형은 아직이다.** 평지 직진·회전까지 확인했다. 계단이나 경사, 넘어짐 복구는 다루지 않는다.
팔을 쓰면서 걷는 것도 아직 시험하지 않았다.

---

## 6. Isaac Sim (4단계)

Isaac Sim **6.1**은 **별도 이미지** `rospider-isaac:humble`을 쓴다. `rospider-dev:humble` 위에 Isaac Sim만
venv(`/opt/isaac-venv`)로 얹은 것이라 OS·ROS·워크스페이스는 그대로다. 이미지가 커서(45 GB) 평소 작업에는
쓰지 않는다. 판·파이썬 버전은 [실행환경](../../../3-사실과출처/실행환경.md), 6.1로 옮긴 이유는
[ADR-0008](../../../../결정기록/ADR-0008-isaac-sim-61.md) — 드라이버 595에서 5.1은 렌더러가 죽는다.
(그 전 5.1 판은 Python 3.11 venv였다. 아래 막힌 곳 51·52는 그때 기록이다.)

```bash
cd ~/rospider/docker
./run.sh isaac-build     # 30~60분, 디스크 40GB 이상 필요
```

### URDF → USD

**호스트에서** 처음 한 번, URDF를 바꾼 뒤에도 실행한다. Gazebo와 같은 시뮬 URDF(`rospider_sim.urdf.xacro`를 `backend:=isaac`로
`ros2 run rospider_sim_description make_sim_urdf`가 펼친 것)를 `rospider_isaac/tools/make_usd.py`로 바꾼다
(질량·관절 한계는 `rospider_sim_description`의 `hardware`).

```bash
cd ~/rospider
./ws/src/rospider_isaac/tools/isaac_sim.sh usd     # build/sim51/rospider.usd (몇 분, 폴더 이름은 5.1 때 그대로)
```

물리만 따로 볼 때는 `rospider_isaac/tools/isaac_check.py <usd>`를 Isaac 이미지 안에서 돌린다 — 관절 29개와
2초 뒤 몸통 높이를 찍는다. 관절 29개는 MuJoCo·Gazebo와 같은 수다.
몸통 높이를 MuJoCo와 비교할 때는 기준 링크가 다르다 (MuJoCo `base_footprint`, Isaac `base_link`).

![Isaac Sim에 올린 ROSpider](../images/04-isaac-usd.png)

### Isaac Sim에서 WASD로 몰기

Gazebo에는 `gz_ros2_control`이 있어 관절 명령을 그대로 먹지만 **Isaac Sim에는 그게 없다.**
그 자리를 `topic_based_ros2_control` + Gazebo와 같은 제어기가 맡고, Isaac 안의 `rospider_isaac/tools/isaac_bridge.py`
(예전 `isaac_teleop.py`)가 `/isaac_joint_commands`를 articulation에 넣고 `/isaac_joint_states`·센서·참값을 낸다
([실험-0017](../../실험-0017-아이작백엔드계약.md)). 보행 노드와 공식 IK는 Gazebo 때 쓰던 것을 그대로 쓴다.
**시뮬레이터만 바꿔 끼운다.**

```
키보드(teleop_wasd_node) ─/cmd_vel→ gait_node ─TCP→ ik_server (ARM64, 공식 IK)
                                     └─/leg_controller/joint_trajectory→ 제어기 (topic_based_ros2_control)
                                                    ⇄ /isaac_joint_* ⇄ isaac_bridge.py → Isaac
```

컨테이너 세 개를 한 번에 띄우는 스크립트를 뒀다. **호스트에서** 실행한다.

```bash
cd ~/rospider
./ws/src/rospider_isaac/tools/isaac_sim.sh start   # IK 서버(compose ik) + Isaac (몇 분). 창 없이: HEADLESS=1, 월드: WORLD=room
./ws/src/rospider_isaac/tools/isaac_sim.sh drive   # ROS 쪽 전체(sim.launch.py backend:=isaac) + WASD. 이 창에서 키를 누른다
```

`drive` 대신 컨테이너 안에서 `ros2 launch rospider_bringup sim.launch.py backend:=isaac`으로 ROS 쪽만 띄우고
`ros2 run rospider_bringup contract_check --wait 60`으로 점검해도 된다 (Gazebo는 꺼 둔다 — 같은 ROS_DOMAIN_ID).

```
W 앞으로   S 뒤로   A 좌회전   D 우회전
Q 좌로 게걸음   E 우로 게걸음   스페이스 정지   +/- 속도   Ctrl+C 종료
```

끝낼 때는 `./ws/src/rospider_isaac/tools/isaac_sim.sh stop`, 상태는 `status`로 본다.
원격에서 화면을 볼 때는 [원격으로 화면 보기](REMOTE.md).

![Isaac Sim에서 걷는 ROSpider](../images/05-isaac-wasd.png)

**이렇게 보이면 성공**: 여섯 다리가 셋씩 번갈아 들리고, 카메라가 로봇을 따라간다.
컨테이너 로그에 2초마다 한 줄이 찍혔다 (아래 로그·측정값은 예전 `isaac_teleop.py`·자체 궤적 때 기록).

```
  76.0s  높이 0.075 m  이동 0.610 m  명령 990건  실시간계수 0.62
```

측정값 (RTX 3090 Ti, 기본 설정):

| 항목 | 값 |
| --- | ---: |
| 관절 | 29개 (MuJoCo·Gazebo와 동일) |
| 서 있는 높이 | 0.075 m (공식 자세 `INITIAL_HEIGHT` 70mm와 맞는다) |
| 실시간 계수 | 0.57 ~ 0.65 |
| 전진 (0.2 m/s 명령) | 시뮬 시간 기준 약 0.18 m/s |
| 정지 명령 후 | 이동값이 그대로 멈춘다 (미끄러져 흐르지 않는다) |

**예전에는 Gazebo와 속도가 크게 달랐다** (같은 보행 명령에 Isaac 약 180 mm/s, Gazebo 62 mm/s, 예전 자체 궤적).
실기체 공시값은 30~50 mm/s다. 처음엔 접촉 처리 차이로 봤지만, 우리 `gait_node`가 **공식 보행 궤적 생성기를
쓰지 않고**(IK만 공식) 자체 공식으로 보폭을 만든 것이 원인이었다 ([확인한 사실](../../../3-사실과출처/확인한사실.md) 5절).
공식 CmdVelGenerator로 바꾼 뒤([실험-0016](../../실험-0016-공식보행궤적.md)) vx 0.04 명령에 Gazebo 49.7 mm/s, Isaac 60.5 mm/s다 —
Isaac이 17~22% 빠르다 ([실험-0017](../../실험-0017-아이작백엔드계약.md)). Isaac용 다리 오도메트리 배율은 `gait_isaac.yaml`에 따로 둔다.

**보행 속도가 실시간 계수에 딸려 간다.** 보행 노드는 벽시계로 50Hz를 쏘는데 시뮬이 그보다 느리게
돌면, 시뮬 안에서는 그만큼 빠른 걸음이 된다. 그래서 물리 4번에 화면 1번만 그린다
(`rospider_isaac/config/isaac.yaml`의 `render_every`). 1로 두면 실시간 계수가 0.33까지 떨어진다.

### MuJoCo에서 WASD로 몰기 (보류)

MuJoCo도 ROS를 모른다. Isaac과 같은 구조로 `tools/mj_teleop.py`가 관절 명령을 받아
액추에이터에 넣는다. 보행 노드와 공식 IK는 그대로다 — **시뮬레이터만 또 바꿔 끼운다.**

MuJoCo 액추에이터 이름은 관절 이름과 같아서(`make_mjcf.py`가 그렇게 붙인다) 이름으로 바로 찾는다.

```bash
# 창 1 — 시뮬 (컨테이너 안, 화면 필요)
MUJOCO_GL=glx python3 src/rospider_sim/tools/mj_teleop.py /tmp/rospider.mjcf

# 창 2 — 보행 + 조종 (컨테이너 안). Gazebo·Isaac 때와 같은 두 노드다
ros2 run rospider_locomotion gait_node --ros-args --params-file src/rospider_locomotion/config/gait.yaml &
ros2 run rospider_locomotion teleop_wasd_node
```

공식 IK 서버(`rospider-ik`)가 떠 있어야 한다. 없으면 5절의 명령으로 먼저 띄운다.

![MuJoCo에서 걷는 ROSpider](../images/06-mujoco-wasd.png)

측정값:

| 항목 | 값 |
| --- | ---: |
| 실시간 계수 | **1.00** (셋 중 가장 가볍다) |
| 몸통 높이 | 0.076 m |
| 전진 (0.2 m/s 명령) | 약 175 mm/s |
| 정지 명령 후 | 즉시 멈춘다 |

**아이작과 값이 거의 같다** (높이 0.075 m, 175 vs 180 mm/s). 두 시뮬이 서로를 검증해 준 셈이다.
가재보만 18.6 mm/s로 크게 다른데, 충돌 형상이 원본 메시 그대로라 발이 미끄러지기 때문이다.

**높이는 몸통(`base_link`)으로 잰다.** 루트 프레임 `base_footprint`는 발밑 기준이라
공식 자세처럼 몸을 낮추면 −0.04 m 같은 값이 나와 주저앉은 것처럼 보인다. 실제로는 서 있다.

## 7. 센서·상태 추정·RViz

여기까지는 "걷는다"였다. 이제 **로봇이 자기가 어디 있는지 아는 단계**다.
구성은 공식 그대로다 — 공식 저장소의 `driver/controller`가 하는 일을 시뮬로 옮겼다.

```
/scan_raw ─→ laser_filters ─/scan→ rf2o ─/odom_rf2o→ ┐
                                                     ├─ ekf_node ─→ /odom + TF
/imu_corrected ─→ imu_filter_madgwick ─/imu─────────┘
```

**실기체 체인을 한 칸씩 그대로 옮겼다.**

| 실기체 | 시뮬 |
| --- | --- |
| LD19 드라이버 → `/scan_raw` | gz 라이다 500빔 → `/scan_raw` |
| `laser_filters` (0.2~15 m) → `/scan` | 같은 설정 + 각도 크롭 (드라이버가 하던 몫) |
| `ros_robot_controller/imu_raw` → `imu_calib` → `imu_corrected` | gz IMU 250 Hz → `imu_lowpass_node` → `imu_corrected` (50 Hz) |
| `imu_filter_madgwick` → `/imu` | 같은 노드, 같은 파라미터 |
| `rf2o` + `ekf_node` → `/odom` | 같음 |

`imu_calib`(실기체 IMU **편향 보정**) 자리는 시뮬 전용 `imu_lowpass_node`(`rospider_gazebo`)가 맡는다 — gz IMU에도
자이로 편향이 있어, 멈춰 있을 때 축마다 평균을 잡아 뺀다 (막힌 곳 99·121).

**EKF가 믿는 것** — 공식 `ekf.yaml`: rf2o의 vx·vyaw, IMU의 yaw·vyaw뿐이고 **다리 오도메트리는 없다**.
기본으로 겹쳐 쓰는 `ekf_legged.yaml`(`legged_ekf:=true`): 전진·옆 속도는 다리 오도메트리(`/odom_gait`),
회전은 **자이로 yaw rate만**. rf2o는 회전 중 전진 속도와 회전율을 둘 다 틀리게 내서 입력을 껐다 (막힌 곳 95·119).

### 준비

`rf2o_laser_odometry`는 apt 판을 쓰지 않고 소스로 받아 한 번 빌드한다 (Jazzy 시절 바이너리가 없어 정한 방식을 그대로 둔다).

```bash
# 호스트에서
git clone --depth 1 -b ros2 https://github.com/MAPIRlab/rf2o_laser_odometry.git \
  ws/src/rf2o_laser_odometry
# 컨테이너 안
colcon build --symlink-install   # rf2o_laser_odometry 포함
```

### 띄우기

빈 월드는 **상태 추정 검증에 못 쓴다.** 라이다가 볼 것이 없어 rf2o가
`Eigensolver couldn't find a solution`만 반복한다. 벽·기둥이 있는 우리 방 월드를 쓴다.
(아래 그림·결과는 Jazzy 시절 Nav2 표준 창고 월드 `nav2_minimal_tb4_sim` 기준이다. 그 월드는 Humble 설치에 없다.)

```bash
# 컨테이너 안, /home/dev/ws — 방 월드 + 보행 + 상태 추정 + RViz
ros2 launch rospider_bringup sim.launch.py world:=room gui:=true mode:=odom rviz:=true

# 나눠 띄우려면 (보행 노드는 5절)
ros2 launch rospider_gazebo gazebo.launch.py \
  world:=$(ros2 pkg prefix rospider_gazebo)/share/rospider_gazebo/worlds/rospider_room.sdf
ros2 launch rospider_navigation localization.launch.py     # 다른 창 — 상태 추정 + RViz
```

![창고 월드에서 라이다와 상태 추정](../images/07-rviz-localization.png)

**이렇게 보이면 성공**: RViz에 로봇 모델, 라이다 점이 선반·벽 모양으로 찍히고,
걸으면 초록 화살표(`/odom`)가 뒤에 궤적을 남긴다.

### 얼마나 맞나

25초 동안 0.2 m/s로 직진시키고 Gazebo 실제 위치와 비교했다.

| | 이동 거리 | 오차 |
| --- | ---: | ---: |
| 실제 (Gazebo) | 1.330 m | — |
| EKF (`/odom`) | 1.350 m | **+1.5%** |
| rf2o 원본 | 1.371 m | +3.1% |

EKF가 rf2o보다 낫다. IMU의 yaw가 방향을 잡아 주기 때문이다.
**실기체 필터 체인을 붙이기 전에는 오차가 −29%였다.** 0.2 m 아래를 버리는 공식 필터가
자기 다리 반사를 걷어내면서 정확도가 올라갔다. 공식 설정에는 이유가 있다.

### 센서 현황

| 토픽 | 내용 | 주기 | 프레임 |
| --- | --- | ---: | --- |
| `/scan_raw` | 라이다 원본 500빔 360°, 0.05~12 m | 10 Hz | `lidar_frame` |
| `/scan` | 필터 통과분 (0.2~15 m, 앞 240°) | 10 Hz | `lidar_frame` |
| `/imu_corrected` | IMU 원본 (실기체의 보정 출력 자리) | 50 Hz | `imu_link` |
| `/imu` | madgwick 필터 결과 | 50 Hz | `imu_link` |
| `/depth_cam/rgb/image_raw` | 컬러 640×400, 수평 73.8° | 12 Hz | `depth_cam_lens` |
| `/depth_cam/depth/points` | 포인트클라우드 | 12 Hz | `depth_cam_lens` |
| `/odom_rf2o` | 라이다 오도메트리 | 5 Hz | `odom` |
| `/odom` | **EKF 추정** | 30 Hz | `odom` |

**센서 값은 실기체 사양을 따른다.**

| 항목 | 실기체 | 시뮬 |
| --- | --- | --- |
| 라이다 | **STL-19P D500** — 판매처 사양 초당 5,000점, 0.03~12 m. 공식 코드는 LD19 드라이버를 띄운다 (LD19는 초당 4,500점, 0.02~12 m) ([하드웨어](../../../3-사실과출처/하드웨어.md)) | 500빔 10 Hz, 0.05~12 m (예전 450빔) |
| 각도 크롭 | 드라이버가 120~240°를 버린다 (`enable_angle_crop_func`) | `laser_filters`에서 같은 구간을 버린다 |
| 거리 필터 | `laser_filters` 0.2~15 m | 같은 설정 파일 |
| IMU | `ros_robot_controller`가 0.02초마다 발행 (50 Hz) | 50 Hz |
| 깊이 카메라 | Aurora930 Pro — 본문 사양 640×400 @12 fps, 수평 73.8°, 인식 0.3~3 m. 위키는 수평 71°, 5~15 fps라 출처가 다르다 ([하드웨어](../../../3-사실과출처/하드웨어.md)) | 640×400, 수평 73.8°, 12 Hz (예전 71°·15 Hz). 센서 렌더러는 **ogre2** — ogre는 빈 장면만 냈다 (막힌 곳 90) |

**딱 한 군데만 실기체와 다르다.** 라이다 최소 거리를 0.02가 아니라 **0.05 m**로 뒀다.
시뮬에서는 라이다가 **자기 하우징**(반경 약 3 cm)을 보기 때문이다 — 당시 450빔 중 204개가
2~3 cm에서 끊겼다. 실기체는 자기 하우징을 보지 않는다. gz는 이 값을 근접 평면으로 쓰므로
0.05면 하우징만 사라지고 다리는 그대로 보인다. 다리 반사는 실기체와 똑같이
`laser_filters`가 0.2 m 기준으로 거른다.

각도 크롭은 **정면이 0°라는 가정**이다. 실기체 드라이버의 각도 기준은 실물로 확인해야 한다.

### 아직 안 한 것

SLAM(`slam_toolbox`)과 Nav2는 붙이지 않았다. `/odom`과 TF가 나오므로 바로 이어갈 수 있다.
공식 저장소에 `slam/`, `navigation/` 패키지와 RViz 설정이 그대로 있다.

## 8. SLAM으로 지도 만들기

`/odom`과 TF가 있으니 SLAM은 그 위에 얹기만 하면 된다. 공식과 같은 `slam_toolbox`다.

```
/scan + TF(odom→base_footprint) ─→ sync_slam_toolbox_node ─→ /map + TF(map→odom)
```

설정(`rospider_navigation/config/slam.yaml`)은 공식 `slam/config/slam.yaml`을 그대로 가져왔고 `use_sim_time`만 켰다.

```bash
# 가재보와 상태 추정이 떠 있는 상태에서 (한 번에: ros2 launch rospider_bringup sim.launch.py mode:=slam)
ros2 launch rospider_navigation slam.launch.py

# 돌아다닌 뒤 지도 저장
ros2 run nav2_map_server map_saver_cli -f ~/ws/build/sim/warehouse_map
```

![SLAM으로 만든 창고 지도](../images/08-slam-map.png)

**Humble에서는 slam_toolbox가 일반 노드**라 공식처럼 띄우면 된다 (`slam.launch.py` 기본 `lifecycle:=false`).
Jazzy에서는 **lifecycle 노드**라 `Node`로 띄우면 `unconfigured`로 가만히 있었다 — 토픽도, 지도도,
**오류 메시지조차** 안 나온다(`ros2 lifecycle get /slam_toolbox`로 드러남). 그때를 위해 `lifecycle:=true`면
`LifecycleNode`로 띄우고 configure → activate를 직접 쏘게 남겨 뒀다.

결과 (창고 월드, 2분 남짓 주행):

| 항목 | 값 |
| --- | ---: |
| 지도 크기 | 24.6 × 24.4 m (5 cm 격자) |
| 점유 칸 | 4,731 |
| 탐색된 자유 공간 | 84,744칸 (약 212 m²) |
| 미탐색 | 150,621칸 |
| `/map` 갱신 | 0.5 Hz (`map_update_interval: 2.0`) |

앞 240°만 보는 라이다로 만든 지도다. 뒤를 못 보니 같은 자리를 한 번 더 지나가야 뒤쪽이 채워진다.
실기체도 같은 조건이다.

### 다음

TB3 House에서는 정해 둔 경로로 걸으며 지도를 만들고 저장한다. 집처럼 방이 여럿인 월드에서는 slam_toolbox 지도가
일그러져 **Cartographer 2D**를 쓴다 ([이슈-0006](../../../5-막힌것/이슈-0006-SLAM-지도가-일그러짐.md), 결과는
[실험-0022](../../실험-0022-SLAM매칭벌점.md)·Isaac은 [실험-0023](../../실험-0023-Isaac교차검증과위치추정.md)):

```bash
ros2 launch rospider_bringup sim.launch.py world:=tb3_house mode:=slam mapper:=cartographer x:=-1.0 y:=0.45
ros2 run rospider_navigation route_drive tb3_house --save ~/maps/tb3_house
```

지도가 나왔으니 Nav2를 붙이면 목표점 주행이 된다: `ros2 launch rospider_bringup sim.launch.py mode:=nav map:=<지도.yaml>`
(또는 `ros2 launch rospider_navigation navigation.launch.py`). 명령과 결과는 [COMMANDS.md](COMMANDS.md)·[실험-0011](../../실험-0011-자율주행개선.md), TB3 House 다섯 목표는 [실험-0023](../../실험-0023-Isaac교차검증과위치추정.md).

---

## 막힌 곳

실제로 겪은 것만 적는다. 새로 겪으면 행을 추가한다.

| # | 증상 | 원인 | 해결 |
| --- | --- | --- | --- |
| 1 | `./run.sh`가 어떤 명령을 줘도 `bash: UID: readonly variable`로 즉시 죽는다 | `UID`는 bash 내장 읽기 전용 변수다. `export UID=...`가 실패하고 `set -e` 때문에 스크립트 전체가 끝난다 | `HOST_UID`/`HOST_GID`로 바꾸고 `docker-compose.yml`의 build args도 같이 고쳤다 |
| 2 | 이미지 빌드가 `libgl1-mesa-glx`를 못 찾고 멈춘다 | 이 패키지는 Ubuntu 24.04에서 없어졌다 | `libgl1 libglx-mesa0`으로 바꿨다 |
| 3 | `pip3 install`이 `Cannot uninstall psutil ... RECORD file not found`로 멈춘다 | 24.04는 PEP 668이 적용돼 시스템 파이썬이 apt 관리 대상이다. `open3d`가 apt가 깐 `psutil`을 덮어쓰려다 실패한다 | `--break-system-packages`를 붙이고 numpy·scipy·opencv·yaml은 apt로 옮겼다. `open3d`는 쓰지 않으므로 뺐다 |
| 4 | 빌드 막바지에 `unable to find user dev: no matching entries in passwd file` | 24.04 베이스 이미지에 이미 UID 1000(`ubuntu`)이 있어 `useradd`가 실패한다. `\|\| true`가 오류를 삼켜 다음 단계에서야 터진다 | 그 UID를 쓰는 사용자를 먼저 지우고, `useradd`의 `\|\| true`를 뗐다 |
| 5 | 컨테이너 안에서 `ros2: command not found` (GUI 셸에서는 된다) | Ubuntu 기본 `.bashrc`는 비대화형 셸이면 첫 줄에서 `return`한다 | 같은 설정을 `/etc/profile.d/10-rospider.sh`에도 넣었다 |
| 6 | 만들어 둔 `/tmp/rospider.urdf`가 사라졌다 | `--force-recreate`로 컨테이너를 다시 만들면 `/tmp`가 초기화된다. `/home/dev/ws`만 호스트 마운트다 | `xacro`를 다시 돌린다. 오래 쓸 파일은 `/home/dev/ws` 아래 둔다 |
| 7 | 공식 `display.launch.py`가 `KeyError: 'need_compile'`로 죽는다 | `need_compile` 환경변수를 요구하고, 값이 `True`가 아니면 실기체 경로로 폴백한다. `use_sim_time` 기본값도 `true`고, `rviz.launch.py`는 선언 없는 `nav2_common`을 import한다 | 공식 launch 대신 노드 3개를 직접 띄운다 (3절) |
| 8 | MJCF 루트 바디가 `coxa_LF`로 나오고 body가 30개뿐이다 | MuJoCo가 고정 조인트로 이어진 링크를 월드에 융합한다. 몸통이 정적 월드에 빨려 들어가 freejoint를 붙일 바디가 없다 | URDF에 `<mujoco><compiler fusestatic="false" .../></mujoco>`를 심는다. 제대로 되면 body 52개, 루트는 `base_footprint` |
| 9 | `mj_check.py`가 `equality 10개, 5개여야 한다`로 실패한다 | MuJoCo 3.13이 URDF의 `<mimic>`을 equality로 이미 옮겨 놨는데 또 넣었다 | 있는 구속은 건드리지 않고 빠진 것만 채우도록 고쳤다 |
| 10 | MuJoCo에서 몸통이 0.019 m로 바닥에 붙어 있다 | 관절 목표가 전부 0이면 다리가 펴져 주저앉는다. URDF에 "서 있는 자세"가 없다 | `config/mujoco.yaml`의 `stance`를 명령한다 (femur −0.9, tibia +0.7) |
| 11 | Gazebo launch가 `executed command showed stderr output ... Using load_yaml() directly is deprecated`로 죽는다 | launch의 `Command()`는 stderr가 한 줄이라도 있으면 실패로 본다 | xacro에서 `load_yaml(...)` 대신 `xacro.load_yaml(...)`을 쓴다 |
| 12 | 스폰은 성공하는데 `/controller_manager` 서비스가 영영 안 뜬다 | 이전 단계에서 띄운 `robot_state_publisher`가 살아서 `/robot_description`에 **래퍼 없는 URDF**를 함께 흘린다. 스폰이 그걸 집으면 `gz_ros2_control` 플러그인이 없다 | 실행 전에 `tools/stop_sim.sh`로 남은 프로세스를 정리한다 |
| 13 | `docker compose exec ... pkill -f "gz sim"`을 했더니 명령이 exit 137로 죽는다 | `pkill -f`가 자기 자신의 명령줄까지 잡는다 | 정리는 `tools/stop_sim.sh` 스크립트로 한다. 스크립트 안에서는 패턴이 자기를 잡지 않는다 |
| 14 | 센서 토픽이 목록에는 있는데 데이터가 한 개도 안 온다 | gz 기본 `empty.sdf` 월드에 `Imu`·`Sensors` 시스템 플러그인이 없다. 센서가 등록만 되고 아무것도 발행하지 않는다 | 두 플러그인을 넣은 `worlds/rospider_empty.sdf`를 쓴다 (기본값) |
| 15 | gz 쪽은 정상 속도인데 ROS 쪽 `/scan`·`/imu`가 10분의 1로 떨어진다 | `ros_gz_bridge`는 한 노드에서 전부 처리한다. 640×480 포인트클라우드가 그 노드를 막는다 | 카메라 계열 항목에 `lazy: true`를 준다. 구독자가 붙을 때만 흐른다 |
| 16 | Gazebo 창은 떴는데 로봇이 안 보인다 | 기본 카메라가 멀리 있다. 이 로봇은 가로 약 0.3 m라 점으로 보인다 | 월드에 `<gui>`와 `<camera_pose>`를 넣어 가까이서 시작하게 했다 |
| 17 | 화면 구석 RTF가 1.81%인데 센서는 정상 속도로 나온다 | GUI의 RTF 표시는 순간값이라 시작 직후나 렌더링이 튈 때 크게 흔들린다 | `/clock`이 실제로 얼마나 진행했는지로 잰다. 측정값은 0.88이었다 |
| 18 | Isaac Sim이 `Failed to resolve extension dependencies`로 죽는다 (`isaacsim.anim.robot.schema` 없음) | `isaacsim[all]`에는 **확장 캐시가 빠져 있다.** `extscache`가 별도 extra라, 없으면 Kit이 실행할 때 확장을 인터넷에서 받으려다 실패한다 | `isaacsim[all,extscache]`로 설치한다. 압축 5.9GB, 설치 후 약 12GB가 더 붙는다 |
| 19 | `URDFParseAndImportFile` 명령이 없다 (`URDF 명령: []`) | 6.1에서 명령 방식이 없어지고 `URDFImporter` / `URDFImporterConfig` 클래스로 바뀌었다 | `make_usd.py`가 새 API를 쓴다. 5.x 예제를 그대로 옮기면 안 된다 |
| 20 | `'NoneType' object has no attribute 'is_homogeneous'` | 관절 뷰를 만든 뒤에 `world.reset()`을 불렀다. 물리 백엔드가 안 붙는다 | `world.scene.add(robot)`를 **reset 전에** 한다 |
| 21 | 변환은 성공인데 스테이지에 물리 API도 조인트도 없다 | **6.1 변환기는 물리를 `Physics` variantSet으로 분리하고 기본값이 "없음"이다.** 고르지 않으면 껍데기만 열린다 | `physics`(Newton) 변형을 선택한다. `config/isaac.yaml`의 `physics_variant` |
| 22 | prim을 훑어도 아무것도 안 나온다 | `open_stage`는 비동기다. payload가 붙기 전에 훑으면 비어 보인다 | `stage.Load('/')` 후 `app.update()`를 20번쯤 돌린다 |
| 23 | GUI에서 로봇이 점으로 보인다 | Gazebo와 같다. 기본 카메라가 멀다 | `set_camera_view(eye=[0.7,0.7,0.45], target=[0,0,0.12])` |
| 24 | 속도를 크게 주면 오히려 제자리에 선다 | 보폭이 다리가 닿는 범위를 넘어 공식 IK가 `Unreachable position`을 낸다. 노드가 그 주기를 통째로 건너뛴다 | `max_step_mm`으로 보폭을 자른다 (기본 120mm). 0.5 m/s 명령에서도 멈추지 않는다 |
| 25 | 보행 주기를 1.0초로 줄였더니 로봇이 넘어져 몸통 z가 −0.046 m가 됐다 | 위치 제어 관절이 빠른 궤적을 못 따라간다. 발이 제때 안 내려온다 | 주기를 1.6초로 되돌린다. 더 빠르게 하려면 게인부터 올려야 한다 |
| 26 | 공식 IK 각도를 넣었는데 발끝이 공식 좌표와 25mm 다르다 | 부호 문제가 아니다(`calibrate_signs.py`로 확인, +1/+1/+1이 맞음). 공식 IK의 링크 길이 모델과 URDF 치수가 다르다 | 걷기에는 지장 없다. 정밀 배치가 필요하면 URDF 치수를 실측해 맞춘다 |
| 27 | Isaac에 로봇은 떴는데 `/leg_controller/joint_trajectory`를 아무리 쏴도 안 움직인다 | Isaac Sim에는 `gz_ros2_control` 같은 ROS 컨트롤러가 없다. 토픽을 받아 줄 것이 아무것도 없다 | `tools/isaac_teleop.py`가 그 다리 역할을 한다. 관절 이름으로 dof 번호를 찾아 `ArticulationAction`으로 넣는다 |
| 28 | Isaac 컨테이너 안에서 `rclpy`를 쓸 수 있을지 확신이 안 선다 | Isaac 6.1은 Python 3.12를 쓰고 24.04의 ROS Jazzy도 3.12다. venv를 `--system-site-packages`로 만들어 두면 그대로 보인다 | 확인 완료. 컨테이너끼리는 `--network host --ipc host`로 DDS가 통한다 |
| 29 | 걸음이 실제보다 빠르고 발이 미끄러진다 | 보행 노드는 **벽시계**로 50Hz를 쏘는데 Isaac이 실시간의 3분의 1로 돌면 시뮬 안에서는 3배 빠른 걸음이 된다 | 물리 4번에 화면 1번만 그린다 (`render_every`). 실시간 계수가 0.33 → 0.6으로 올랐다 |
| 30 | 걷다 보면 로봇이 화면 밖으로 나간다 | 카메라가 원점에 고정돼 있다 | 2초마다 몸통 위치로 카메라를 옮긴다 (`isaac_teleop.py`의 `look_at`) |
| 31 | 보행 노드가 `publisher's context is invalid`로 죽는다 | `docker compose exec`로 띄운 백그라운드 노드는 그 exec 세션이 끝나면 같이 죽는다 | 계속 돌릴 것은 `exec -d`로 띄운다. `isaac_sim.sh drive`는 WASD를 끄면 보행 노드도 같이 끄도록 해 뒀다 |
| 32 | MuJoCo에서 공식 자세를 주면 높이가 −0.04 m로 나와 주저앉은 줄 알았다 | 루트 프레임 `base_footprint`는 발밑 기준이다. 몸을 낮추면 이 프레임이 지면 아래로 내려간다 | 몸통(`base_link`)으로 잰다. 그러면 0.076 m로 Isaac(0.075 m)과 맞는다 |
| 33 | `import mujoco.viewer`를 함수 안에서 했더니 위쪽 `mujoco.MjModel` 호출이 `UnboundLocalError`로 죽는다 | 함수 안 import가 `mujoco`를 지역 이름으로 만든다. 모듈 최상단 import가 가려진다 | `import mujoco.viewer as mj_viewer`로 다른 이름에 묶는다 |
| 34 | 공식 IK 서버에 두 번째로 붙으면 연결이 시간 초과된다 | `ik_server.py`는 한 번에 한 연결만 받는다 (listen backlog 1) | 보행 노드를 끄고 붙거나, 물어볼 것은 보행 노드 한쪽으로 몰아서 쓴다 |
| 35 | MuJoCo 뷰어를 켜면 실시간 계수가 0.17로 떨어진다 (헤드리스는 1.00) | 실시간 계수를 누적 평균으로 쟀다. 창 띄우고 GL을 초기화하는 수십 초가 계속 섞인다 | 구간별로 잰다. 고치고 보니 실제로는 1.00이었다. 뷰어 갱신도 60Hz로 제한한다 |
| 36 | 조금 걷다 보면 로봇이 허공에 뜬 것처럼 보이고 배경이 검다 | MuJoCo에서 plane은 충돌은 무한이지만 **그려지는 것은 size까지**다. 기본 5 m를 넘어가면 바닥이 안 그려진다 | `config/mujoco.yaml`의 `floor_size`를 키운다 (기본 25 m) |
| 37 | 센서 토픽의 `frame_id`가 `rospider/base_footprint/lidar`처럼 나와 RViz·rf2o·EKF가 전부 못 쓴다 | gz가 붙이는 이름이다. TF에는 그런 프레임이 없다 | 센서에 `<gz_frame_id>lidar_frame</gz_frame_id>`를 넣어 URDF 링크 이름으로 맞춘다 |
| 38 | rf2o가 이동 거리를 8배로 부풀리고 속도가 ±2.4 m/s로 튄다 | 스캔에 로봇 자신을 맞은 점(고정 거리)과 무효 빔이 섞여 있다 | 실기체와 같은 `laser_filters` 체인(0.2~15 m + 각도 크롭)을 앞에 붙인다. 오차 +1.5%까지 내려갔다 |
| 39 | 스캔 최소 거리가 계속 0.20 m로 찍힌다 (설정은 0.35인데) | gz 서버가 **두 개** 떠 있었다. 옛 서버가 옛 모델로 계속 발행하고 있었다 | 실행 전 `[g]z sim` 패턴으로 전부 죽인다. `pkill -f "gz sim"`은 자기 셸까지 잡으므로 대괄호를 쓴다 |
| 40 | `ekf_node`는 도는데 `/odom`이 없다 | robot_localization의 기본 출력 이름은 `odometry/filtered`다 | 공식처럼 `('odometry/filtered', 'odom')`으로 remap한다 |
| 41 | 빈 월드에서 rf2o가 `Eigensolver couldn't find a solution`만 반복한다 | 스캔매칭할 특징이 없다. 벽 하나로는 부족하다 | Nav2 창고 월드를 쓴다. 이미 깔려 있다 (`nav2_minimal_tb4_sim/worlds/warehouse.sdf`) |
| 42 | 라이다가 자기 다리를 본다 | 빔이 반경 0.24 m 안의 다리·팔을 맞는다. 그 점들은 로봇과 함께 움직여 "제자리"로 읽힌다 | 실기체와 같다. 공식도 `laser_filters`로 0.2 m 아래를 버린다. 그 설정을 그대로 쓴다 |
| 43 | slam_toolbox가 로그 한 줄 찍고 멈춘다. `/map`도 없고 `/scan` 구독도 안 한다 | Jazzy의 slam_toolbox는 **lifecycle 노드**다. `Node`로 띄우면 `unconfigured`에 머문다. 오류도 안 낸다 | `ros2 lifecycle get /slam_toolbox`로 확인하고, `LifecycleNode` + configure·activate 전이로 띄운다 |
| 44 | 라이다 최소 거리를 LD19 사양(0.02 m)으로 두니 450빔 중 204개가 2~3 cm에서 끊기고, 필터를 지나면 유효 빔이 0이 된다 | 시뮬에서는 라이다가 **자기 하우징**(반경 약 3 cm)을 본다. 실기체는 자기 하우징을 보지 않는다 | 최소 거리를 0.05 m로 둔다. gz는 이 값을 근접 평면으로 쓰므로 하우징만 사라지고 다리는 그대로 보인다 |
| 45 | 센서 값을 "잘 되게" 조정하고 싶어진다 (빔 수를 올리는 등) | 시뮬에서만 잘 되는 값은 실기체로 옮길 때 그대로 틀린다 | 실기체 사양을 먼저 찾아 맞춘다. 여기서는 그렇게 했더니 오차가 29% → 1.5%로 **좋아졌다** — 공식 필터 설정에 이유가 있었다 |
| 46 | 22.04/Humble로 옮기니 로봇을 띄우는 순간 시뮬이 멈춘다 (CPU 100%) | **멈춘 게 아니라 물리 솔버가 갈리는 것이다.** 충돌 형상이 원본 메시(삼각형 158만)라 접촉 계산이 폭발한다 | `tools/make_sim_urdf.py`가 충돌을 발끝 구로 바꾼다. 실시간 계수 0.003 → 0.99 |
| 47 | Fortress에서 월드만 띄워도 시뮬 시간이 안 간다 | `<physics type="ignored">`는 Harmonic 값이다 | `type="ode"`로 바꾼다 |
| 48 | Fortress 센서가 `Couldn't open X display`로 죽는다 | SSH 세션은 `DISPLAY`가 비어 있다. Fortress 센서 렌더링은 X가 필요하다 | compose에 `DISPLAY=${DISPLAY:-:0}` |
| 49 | EGL dri2 생성 실패 뒤 서버가 멈춘다 | `<render_engine>ogre2</render_engine>`. Fortress 기본 월드도 `ogre`를 쓴다 | `ogre`로 바꾼다 |
| 50 | 충돌 단순화 스크립트를 붙였더니 launch가 `executed command showed stderr output`으로 죽는다 | `Command()`는 stderr가 한 줄만 있어도 실패로 본다 (11번과 같은 함정) | 진행 메시지를 `--verbose`로 돌리고 기본은 조용히 간다 |
| 51 | `pip install isaacsim==5.1.0`이 버전을 못 찾는다 | Isaac 5.1은 **Python 3.11** 전용이다. 22.04 기본은 3.10 | deadsnakes PPA로 3.11 venv를 만든다 (`Dockerfile.isaac`) |
| 52 | Isaac 안에서 `import rclpy`가 3.10용 확장 모듈을 읽다 죽는다 | 베이스 이미지(osrf/ros) **entrypoint가 시스템 ROS를 source**해 PYTHONPATH에 3.10 rclpy가 먼저 잡힌다 | `--entrypoint /bin/bash` + Isaac이 가져온 3.11용 Humble rclpy(`isaacsim.ros2.bridge/humble`)를 `LD_LIBRARY_PATH`로 |
| 53 | Isaac 라이다가 900빔이고, 아무것도 없는 방향이 12 m 벽처럼 보인다 | PhysX 라이다 깊이가 (수평 450, 수직 2)로 온다. 무반사는 최대 거리로 채운다 | 한 줄만 쓰고, 최대 거리 값은 무한대로 바꾼다 |
| 54 | Isaac에서 보행이 느리고 rf2o 속도가 몇 배로 튄다 | `/clock`을 `스텝 수 × dt`로 셌다. 화면 그리는 스텝은 물리를 여러 번 진행한다 | `world.current_time`을 쓴다 |
| 55 | Isaac 라이다 전 빔이 0.05 m (최소 거리) | 광선 원점이 라이다 하우징·몸통 **볼록 껍질 안**이다 | 발(`end_*`)·손가락 말고는 충돌을 끈다. Gazebo·MuJoCo와 같은 구성이 된다 |
| 56 | `make_usd.py`에 준 관절 게인이 안 먹는다 | 5.1 임포터가 강성 625·감쇠 0의 acceleration 드라이브로 박는다. 게다가 USD 각 게인은 **°당** 단위다 | 실행 때 DriveAPI로 덮어쓴다. rad 기준 값에 π/180을 곱한다 |
| 57 | Isaac에서 걷기 시작 2초 만에 옆으로 넘어진다 | URDF 다리 토크 상한이 1 N·m다. 실기체 HX-35H은 35 kg·cm ≈ 3.43 N·m | 다리 `maxForce`를 실기체 값으로 (`isaac.yaml` `leg_max_force`) |
| 58 | 직진 명령에 Isaac 로봇이 돈다 (15초에 125°) | 전 링크 볼록 껍질이 바닥에 걸려 앞다리 관절이 명령에서 1 rad 넘게 밀렸다 | 55번과 같은 조치. 곧게 걷는다 (y 오차 5 mm 이내) |
| 59 | EKF가 "반대로 간다"고 한참 스캔 방향만 의심했다 | 추정기가 아니라 **로봇이 실제로 돌고 있었다**. 로그에 이동 거리만 찍고 방향은 안 찍었다 | 추정을 의심하기 전에 참값의 x·y·yaw부터 찍는다 |
| 60 | 인스턴스 prim의 충돌을 끄려다 `Iterator points to expired instance proxy`로 죽는다 | 인스턴스 안쪽은 못 고친다. 순회하면서 인스턴스를 풀면 순회 중인 프록시가 사라진다 | 경로를 먼저 모으고 → `SetInstanceable(False)` → 그 경로로 고친다 |
| 61 | Isaac 그리퍼 손가락이 공중에서 헛돈다 | 5.1 임포터가 mimic API의 **기준 관절을 비워 두고** 한계를 ±무한으로 둔다 | 채우면 살아난다 (gearing 부호는 임포터 값이 맞다, PhysX: q + gearing·q_ref = 0). 여기서는 Gazebo처럼 mimic을 떼고 6개를 각자 위치 제어한다 |
| 62 | Isaac 팔이 기운 쪽으로 0.2 rad 처진다 | 중력인데 실효 강성이 설정의 1/60쯤이다. 같은 설정에서 다리는 버틴다. 원인 미확인 | 팔만 강성을 10배로 (`isaac.yaml` `drive.arm`) |
| 63 | Isaac에서 팔을 움직이면 로봇이 밀리거나 수 m 튕겨 뒤집힌다 | 브리지가 궤적의 마지막 점으로 바로 뛰었다 (`time_from_start` 무시) | Gazebo 궤적 컨트롤러처럼 `time_from_start` 동안 선형 보간한다. 한동안 mimic 탓인 줄 알고 헛손질했다 |
| 64 | MuJoCo `/joint_states`에 관절이 하나도 없다 (RViz 다리가 안 움직인다) | `model.jnt_type[j]`는 numpy int라 MuJoCo 열거형과 `in`/`==`로 비교하면 늘 거짓이다 | `int()`로 바꿔 비교한다. 코드 규칙을 적용하며 검토하다 찾았다 |
| 65 | Isaac을 먼저 띄우고 한참 뒤 `gait_node`를 켜면 로봇이 기울고 잘 못 걷는다 (1 m 대신 6 cm) | Isaac은 MuJoCo 자세(몸통 0.062 m)로 서 있다가, 보행 노드의 첫 명령(0.04 s짜리)으로 보행 자세(−0.041 m)까지 **10 cm를 한 번에 떨어진다** | 지금은 `gait_node`를 먼저 띄우고 Isaac을 올린다 (시작하며 자세를 맞춘다). 근본 해결은 보행 노드가 첫 명령을 몇 초에 걸쳐 보내는 것 — 실기체 서보 보호에도 필요하다 (미적용) |
| 66 | Gazebo 방 월드에서 블록이 가만히 있어도 1분에 4 cm씩 밀리고 한쪽 끝이 6 mm 떠 있다 | DetachableJoint는 로드 직후 **붙은 상태로** 시작한다. 블록 셋이 손목에 용접돼 로봇과 함께 끌려간다 (로봇도 블록에 매달려 5.6 mm 뜬다) | 스폰 3초·8초 뒤 detach를 보낸다. 스폰 직후 한 번은 플러그인이 구독 전이라 사라진다 |
| 67 | 3층이 높이는 0.1 mm까지 맞는데 층마다 15 mm씩 쏠린다 | 어깨 높이에 몸통 높이(0.065 m)가 빠져 손이 블록 **6.5 cm 위**에서 닫혔다. 파지 보조가 그 간격 그대로 붙여 높이는 우연히 맞고, 손끝 각도가 바뀔 때마다 그 지렛대가 돈다 | `base_height`를 더한다. 파지 보조가 있으면 "잡혔다"가 증거가 안 된다 — 손가락과 블록 위치를 따로 잰다 |
| 68 | 손가락 사이에 뭔가 있어 블록이 작업대로 눌린다 | 발끝 구를 `end_`로 시작하는 링크에 붙였더니 `end_effector_link`(두 손가락 사이)에도 붙었다 | 발 링크 6개를 이름으로 정확히 고른다 |
| 69 | 블록을 잡는 동안 실시간 계수가 0.02로 떨어진다 | 손가락 원본 메시 충돌 (바깥 손가락 삼각형 5천 개). 볼록 껍질도 메시라 0.007로 더 나빴고, 축 정렬 상자는 기울어진 손가락을 부풀렸다 | 손가락마다 **주축 방향 상자(OBB)** 하나 — 실시간 계수 0.77 이상 |
| 70 | 받침 위에 내려놓으면 받침 블록이 4 cm 밀린다 | 손가락 끝이 공구점보다 31 mm 아래라, 블록 중심을 잡으면 손가락 끝이 블록 바닥보다 20 mm 아래로 나와 받침을 친다 | **손가락 끝 쪽으로 잡는다** (`grasp_height` 0.024 m). 쌓기는 그리퍼 끝이 블록 바닥보다 아래로 나오면 안 된다 |
| 71 | 쌓기 화면에 로봇 다리가 안 보인다 — 몸통이 작업대 윗면에 박혀 있다 | 작업대가 **꽉 찬 상자**였고 로봇을 그 안(x 1.28)으로 순간이동했다. 충돌이 발끝 구뿐이라 몸통·다리가 상자를 그대로 통과했다. 그날 쌓기 결과(3층 xy 6 mm)는 전부 이 상태였다 | 작업대를 상판 + 다리 4개로, 로봇은 작업대 앞 바닥에. 로봇 전 링크에 충돌을 준다 (72). **"결과가 좋다"보다 먼저 "겹치지 않았나"를 본다** |
| 72 | 겹침을 막으려 링크마다 상자 하나를 줬더니 모양이 원본과 다르다 | 상자는 근사가 너무 크다. 정강이 상자가 발과 함께 바닥을 짚었다 | **원본 메시에서 삼각형만 줄인다** (fast-simplification). 104만 → 7.2만. 서 있을 때·걸을 때 실시간 계수 0.9~1.0, 걷기 0.764 m (발끝 구 때 0.754 m) |
| 73 | 삼각형을 2%로 줄이라 했는데 몸통이 18만 → 1.7만에서 안 줄어든다 | CAD에서 나온 메시가 조각(나사·구멍 등) 여러 개라 경계를 지키느라 멈춘다. 공격성(agg)을 올려도 같다 | 그대로 쓴다. 전체 7.2만이면 물리가 실시간으로 돈다 |
| 74 | 로봇을 작업대 앞에 세우자 실시간 계수 0.025 | 앞다리 뿌리 윗면 0.214 m가 상판 밑(0.205 m)보다 높아 상판에 끼었다. 높이를 **링크 원점**(0.199 m)으로 쟀던 게 틀렸다 | **충돌 메시의 실제 최고점**으로 잰다. 상판 밑을 0.230 m로 (윗면 0.245 m) |
| 75 | 작업대 앞으로 순간이동하면 로봇이 z 0.12에 떠서 멈추고 팔이 못 집는다 | 순간이동 높이 0.12 m(서 있는 높이 +6 cm)에서 앞다리가 상판 속에 들어가 끼었다 | 서 있는 높이 근처(0.065 m)로 옮긴다. 장기적으로는 걸어서 온다 |
| 76 | 3층 블록이 기운 채 놓여 떨어진다 (잡는 각 = 놓는 각으로 맞췄는데도) | 기울어진 그리퍼(163°)가 평평한 블록을 잡으면 블록이 **턱에 맞춰 돌아간다**. 붙은 채 그 기울기로 옮겨 놓인다 | 기울여 잡으면 안 된다. 수직(180°) 파지만 쓴다 |
| 77 | 작업대 위에선 3층을 수직으로 못 잡는다 | 팔이 짧아(관절 한계 ±2.09 rad, 공구 82 mm) 수직 파지는 **어깨보다 2.5 cm 아래까지만** 된다. 앞다리가 상판 밑에 들어가려면 윗면이 0.245 m 이상이라 1층 180°, 2층 174°, 3층 163°가 된다. 몸통을 낮춰도 다리도 같이 내려가 관계가 같다 | 작업대에선 2층까지. 바닥에 쌓으면(앞다리 사이) 몸통을 3 cm 낮출 때 1~3층 모두 수직 가능 (계산) — 미시험 |
| 78 | 호스트 재시작 뒤 로봇이 스폰 자세(몸통 z 0.06)로 서 있고, 잰 발·손가락 위치가 다 틀린다 | IK 서버 컨테이너(`rospider-ik`)가 꺼져 보행 노드가 공식 기본 자세를 못 만든다 (`gait.log`: "IK 서버에 연결할 수 없다") | `docker start rospider-ik`. 무엇을 재기 전에 로봇 z가 −0.048인지 본다 |
| 79 | 닫힌 손가락이 블록 안으로 5 mm씩 파고든다 | 2%로 줄인 손가락 메시는 닫힌 면에 구멍이 났다 (모서리 닫힘 83~89%) | 삼각형 6000개 이하 메시(손가락·손목 등 9개)는 원본 그대로 쓴다 |
| 80 | 파지 보조 없이 마찰만으로는 블록이 안 들린다 | Gazebo 위치 제어 그리퍼의 한계. 게다가 −0.62로 멀리 명령하면 막힌 안쪽 관절과 달리 끝 관절이 계속 돌아 패드가 11° 기운다 (실기체 평행 링크에선 불가능) | 닫힘은 닿는 값(−0.22)보다 조금만 더(−0.25). 파지 보조는 **손가락이 블록에 막혔을 때만** 붙인다 (쥠 판정: 안쪽 관절이 덜 닫힌 양 > 0.01 rad — 실기체에선 서보 위치 읽기) |
| 81 | "패드 간격"이 실제와 다르다. 놓는 값 −0.28에서 블록을 안 놓는다 | 링크 원점(TF) 사이 거리를 손가락 표면으로 잘못 봤다. 표면 사이는 0.0에서 34 mm(41 아님), −0.28에서 20 mm(30 아님 — 25 mm 블록을 쥔 채). 손끝도 공구점 아래 31 mm가 아니라 21~23 mm (70번 정정) | `tools/gripper_geometry.py`로 충돌 메시 표면을 순기구학으로 잰다. 열기 +0.2(44 mm), 닫기 −0.25, 놓기 −0.10(31 mm), `grasp_height` 0.019 |
| 82 | 쌓는 중 팔이 멈추고 로봇이 10° 돌아간다 | 공급 더미를 몸통 옆(y ±0.12)에 뒀는데, 앞다리 허벅지·뿌리가 그 위 바닥에서 64~137 mm에 있다. 블록 위 58 mm에 있는 손목이 다리에 걸렸다 | **작업 자세** — 앞다리를 옆·뒤로 벌린다 (보행 노드 자세 바꾸기, 다리 하나씩). 탑·더미는 몸 앞 초승달(x 0.14~0.22 m) 안에, 배치 탐색으로 정한다 |
| 83 | 한 층 블록 셋을 수직 파지 고리(어깨에서 0.081~0.156 m) 안에 못 넣는다 | 탑을 로봇과 나란히 두면 한 층이 어깨에서 보는 거리 차가 8 cm | 탑을 **45° 돌린다** — 거리 차가 0.7배 |
| 84 | 블록을 이웃에 붙여 놓을 수 없다 | 손가락이 블록 옆으로 11 mm씩 나온다 | 층의 첫 블록만 제자리에, 나머지는 20 mm 떼어 놓고 **다 닫은 그리퍼로 밀어** 붙인다 |
| 85 | 잡기·놓기에서 실시간 계수 0.03, "빈손을 쥐었다"며 실패 | 손가락 원본 메시와 **붙지 않은 블록**의 접촉이 비싸다 (붙은 블록은 로봇 일부라 자기 충돌에서 빠져 빠르다). 단계 사이를 벽시계로 기다려 팔이 가기 전에 닫았다 | 기다림을 **시뮬 시계로** (`use_sim_time`). bullet 충돌 검출은 전체가 0.1로 더 느렸고, 손가락 질량 하한·`maxContacts`는 효과 없었다. GUI까지 켜면 0.007 — 헤드리스로 쌓고 GUI 클라이언트(`ign gazebo -g`)를 나중에 붙인다 |
| 86 | 블록이 같은 쪽으로 6~10 mm 어긋난다 | 팔 IK 해석해가 URDF의 작은 어긋남(joint5 옆 2.8 mm, joint4 0.83°)을 무시해 공구점이 최대 5.2 mm 틀렸다 | 해석해를 URDF 그대로의 순기구학으로 뉴턴 보정 (`forward_exact`) → 첫 블록 0.4 mm |
| 87 | 놓은 블록이 팔을 따라 다시 올라간다 (가끔) | 틈 15 mm에 맞춰 조금만 벌리니(−0.16) 한쪽 손가락이 블록에 붙은 채 남아 이웃과 사이에 끼었다 | 틈 20 mm, 놓기 −0.10 (블록 양옆 3.1 mm) |
| 88 | 프로세스를 끄는 명령이 자기 셸까지 죽인다 (exit 137/143) | `pgrep -f`·`awk` 패턴이 `bash -c` 명령줄 자체와 맞는다 | 패턴을 `[g]ait_node`처럼 쓰고, 같은 명령줄에 그 이름(파일명 포함)을 넣지 않는다 |
| 89 | Gazebo가 "월드 이름 요청"에 18분째 응답이 없다 | 재시작 스크립트가 `parameter_bridge`를 안 꺼서 7개가 쌓였다 | 끄는 목록에 `parameter_bridge` 추가 |
| 90 | 카메라 토픽은 15 Hz로 잘 나오는데 영상이 회색 한 색, 깊이 0% | 센서 렌더러 ogre(1)가 **빈 장면**을 그렸다 — 178은 Gazebo 배경색 0.7. 확인 도구가 수신량만 봐서 몰랐다 | 월드의 센서 렌더러를 ogre2로 (GPU가 붙은 컨테이너에선 된다). `gz_check.py`가 영상이 한 색인지도 본다 |
| 91 | 팔 카메라로 작업 영역을 0.3 m 밖에서 볼 수 없다 | 카메라가 link4에 붙어 있어, 관절 한계 안에서 작업 영역과의 거리가 최대 0.29 m. 실기체 깊이 카메라는 0.3 m 안을 못 잰다 | 작업 영역은 **컬러 영상 + 알려진 블록 높이**로 위치를 계산한다 (깊이는 못 쓴다) |
| 92 | 회전 명령 0.25 rad/s에서 로봇이 반대로 도는 것처럼 보인다 | **측정 오류** — 15 s 동안 3 rad 넘게 돌아 처음·끝 yaw 차를 ±π로 감았다 | yaw를 0.5 s마다 펼쳐 더한다. 실제는 0.25 → 0.249 rad/s |
| 93 | 제자리 회전하며 SLAM을 돌리면 벽이 여러 겹, 방이 돌아간 지도 | 회전 중 방향 추정이 틀리다: **/odom 128~145%, 원시 자이로 적분 143%, rf2o 70%** (참값 대비). 자이로 설정에 잡음·편향은 없다 | **미해결.** 지도는 예전 것(돌아다니며 만든 것)을 쓴다. 다음: 자이로 값과 참값 각속도를 샘플마다 비교 |
| 94 | 제자리 회전으로 SLAM을 돌리면 지도가 여러 겹 (93번의 원인 1) | gz IMU가 50 Hz 순간값만 내서 50 Hz 보행과 위상이 묶였다 — 자이로 적분 141 % | gz IMU 250 Hz + `imu_lowpass_node`(5개 평균 → 50 Hz). 적분 99 % |
| 95 | (93번의 원인 2) 제자리 회전 40 s에 /odom이 1.3 m 이동 | rf2o가 회전 중 전진 20.8±48 cm/s를 냈고 EKF가 그 vx를 믿었다. 라이다가 회전 중심 10 cm 앞, rf2o는 옆 속도를 못 낸다 | **다리 오도메트리**(`/odom_gait`) + `ekf_legged.yaml` (전진·옆은 다리, 회전은 yaw rate만). 가짜 이동 0 cm, 옆걸음 5 → 88 % |
| 96 | Nav2가 목표 10~15 cm 앞에서 멈추고 복구만 되풀이 (392 s 뒤 실패) | DWB `xy_goal_tolerance` 0.15 > 목표 검사 0.1, `trans_stopped_velocity` 0.25(최고 속도의 5배) → `RotateToGoal`이 '회전만' 상태에 갇힘 | `nav2_legged.yaml` (0.07·0.02, 회전·가속 한계 정리). 82~86 s 성공, 오차 3 cm |
| 97 | 라이다에 잡음을 넣자 Nav2가 시작부터 계획을 못 한다 (30 s 만에 실패) | 자기 다리 반사(약 0.15 m)가 잡음(σ 2 cm)으로 0.2 m 필터를 가끔 넘어 **몸 안**에 장애물이 찍힌다. 몸 안은 광선으로 안 지워진다. 실기체 LD19도 같은 잡음이다 | 코스트맵 `obstacle_min_range` 0.3 m (`nav2_legged.yaml`) |
| 98 | 시험을 되풀이할수록 IMU·오도메트리가 이상해진다 (제자리 30 s에 yaw +24°) | `ros2 launch`를 `kill -9`하면 자식 노드는 안 죽는다. 남은 `imu_lowpass_node` 11개가 새 시뮬의 `/imu_sim`을 받아 `/imu_corrected`에 **함께** 냈다. 코드가 바뀐 뒤엔 서로 다른 편향으로 뺀 값이 섞였다 | 다시 띄우는 스크립트의 kill 목록에 launch의 모든 자식 노드를 넣는다. `ps -eo args \| grep -c '[i]mu_lowpass'`가 1인지 본다. kill 패턴 글자를 같은 명령 줄에 쓰면 자기 셸이 죽는다(137) — 스크립트 파일로 |
| 99 | 걸으며 만든 지도가 15~20° 돌아간 방으로 겹친다 (5분 걷기에 /odom yaw +21°) | 시뮬 자이로 편향(약 0.0006 rad/s)을 아무도 안 뺐다. 실기체는 `imu_calib` `apply_calib`가 켤 때 가만히 있는 100개로 뺀다 — 시뮬만 그 단계가 없었다 | `imu_lowpass_node`가 멈춰 있을 때(100개가 0.004 rad/s 안) 편향을 잡아 뺀다. 시작 몇 초로 시간을 정하면 스폰 흔들림에 걸려 10배로 잡는다 |
| 100 | 오도메트리가 좋은데 SLAM 지도가 더 나쁘다 (벽 10~30 cm 이중, 자세 오차 0.3 m) | 대칭인 네모 방에서 스캔 매처가 틀린 자리에도 높은 점수를 준다. 라이다 범위를 3 m로 자르면 특징이 모자라 더 나쁘다 | 오도메트리를 참값과 먼저 확인하고(`odom_check.py`), 좋으면 `use_scan_matching:=false`로 만든다. 지도는 `map_check.py`로 잰다 (실험-0011 6절) |
| 101 | 밀린 젠가 블록이 5~8° 돈다. 손목·그리퍼 링크 거리로는 닿는 게 안 보인다 | 밀기 동안 손목(joint5)을 시작값에 묶어 둬서, 26 mm 미는 동안 어깨(joint1)가 6.7° 돈 만큼 **그리퍼가 같이 돌았다**. 미는 건 손가락 패드가 아니라 바깥 링크(`l_out`·`r_out`)였다 | 걸음마다 손목을 어깨 회전만큼 되돌린다 (`hold_yaw`). 접촉은 블록에 `contact` 센서를 달아 본다 — Fortress는 `<topic>`을 무시하고 `/world/<w>/model/<m>/link/<l>/sensor/<s>/contact`로 내며, DART에선 법선·힘이 비어 있다 |
| 102 | 밀린 블록이 미는 방향(−140°)이 아니라 **월드 −x로만** 미끄러진다 (긴 축으로 11 mm) | Gazebo(DART)의 마찰은 원뿔이 아니라 **월드 x·y 축 피라미드**다. 대각선으로 밀면 x 성분이 먼저 한계에 닿아 x로만 간다. 45° 돌린 탑이 가장 나쁜 경우다 | 블록 충돌에 `<fdir1>1 0 0</fdir1>` — 피라미드 축을 블록 긴 축에 맞춘다. 실제 마찰은 방향이 없으니 블록 축 방향 밀기에서만 맞다 |
| 103 | 2층부터 셋째 블록이 기울어 떨어진다 (z −10 mm) | 손가락이 블록 옆으로 11.4 mm 나와 떼어 놓는 틈이 20 mm다. 중심이 25.5 + 20 = 45.5 mm라 아래층 끝(37.5 mm) 밖이다. 1층은 바닥이 받쳐 안 보였다 | 끝 쪽(중심에서 31 mm)을 쥐고 긴 축으로 16 mm 비켜 이웃 옆에 놓는다 (손가락은 이웃 끝 너머). 닫은 그리퍼(폭 24.7 mm)로 끝면을 민다 |
| 104 | 시뮬 로봇이 실물의 절반 무게(1.66 kg)인데 다리 질량은 오히려 두 번 들어 있다 | 공식 URDF의 `leg_center_*`(보이지 않는 링크)가 다리 셋(70.7 g)을, `end_*`(발끝)가 정강이(32.3 g)를 **같은 자리에 한 번 더** 담았다 (0.62 kg). 반대로 CAD 링크 질량에는 서보(52 g)가 빠져 있다 | `tools/hardware.py`가 중복을 지우고 서보를 메시 속 제자리에 넣는다. 서보 위치는 `tools/servo_locate.py` (실험-0012) |
| 105 | 손가락이 블록에 닿으면 시뮬이 30~50배 느려진다 (접촉점 한 쌍 250개) | 원본 손가락 메시(삼각형 5천 개)끼리의 접촉. dartsim은 모든 메시를 삼각형 메시로 넘기고 한 쌍에 접촉점 250개까지 낸다. Fortress에는 `max_contacts`가 구현돼 있지 않다 | 바깥 손가락 두 링크 충돌을 원본에 맞춘 상자 16 + 원기둥 2로 (`tools/finger_boxes.py`, 쥐는 면 0.23 mm 안). 접촉점 4~5, 실시간 계수 1.0 (실험-0013) |
| 106 | 도형 손가락으로 바꾼 뒤, 쥐는 순간 몸통 전체가 8.5~16 mm 꺼지고 1 mm/s로 돌아온다 (두 번에 한 번) | 공식 URDF 발끝 링크 `end_*`가 정강이 충돌 메시를 **같은 자리에 한 벌 더** 담는다. 고정 관절이라 정강이에 합쳐져 발마다 겹친 접촉이 생기고, 손가락·블록까지 한 풀이로 묶이는 순간 LCP가 실패한다 (1 mm/s = DART 파고듦 복귀 상한) | `make_sim_urdf.py`가 `end_*` 충돌을 지운다. 4/4회 꺼짐 없음 (실험-0013) |
| 107 | 손가락이 블록에 막히면 팔 전체가 16 mm 눌려 내려간다 | 실물은 평행사변형이라 손가락이 곧게 서지만, 시뮬은 손가락 관절을 서보 몫(0.59 N·m)으로 따로 구동해 막히면 기운다 — 쐐기처럼 팔을 누른다 | 손가락 관절 힘 상한을 구조처럼 5 N·m (`tools/hardware.py` `LINKAGE_EFFORT`) |
| 108 | 계단을 내려오다 옆으로 돌아 멈춘다 (30 mm는 실패, 더 높은 40 mm는 통과) | 열린 루프 `cmd_vel`로 걸어 내려오는 동안 yaw가 −6° → −100°까지 돌았다. 높이 문제가 아니다 | 방향을 붙든다 (`terrain_test.py --heading-gain 1.0`, 실기체는 IMU yaw). 30·40·50 mm 모두 통과 (실험-0014) |
| 109 | 시뮬 두 개를 같이 돌리니 한쪽 시험이 다른 쪽을 끄거나, 두 작업이 같은 배치 파일을 덮어써 블록을 42 cm 옆에 놓았다 | 끄는 스크립트가 프로세스 이름으로만 골랐고, `jenga_task`와 흩뿌린 젠가가 `/tmp/jenga_layout.txt`를 같이 썼다 | 두 번째 시뮬은 `IGN_PARTITION`·`ROS_DOMAIN_ID`로 격리하고 끌 때 환경변수로 가린다. 흩뿌린 젠가는 탑 자리를 자기 파일에만 둔다 |
| 110 | 흩뿌린 블록을 다가가서 카메라로 못 찾는다 (로봇이 −x를 볼 때만) | 로봇 그림자가 블록 반을 덮어 "덩어리의 밝은 절반 = 윗면" 규칙이 깨졌다 | 색을 밝기 비율로 보고, 크기가 안 맞으면 카메라에서 먼 모서리 기준으로 맞춘다 (실험-0015) |
| 111 | 바닥에서 집은 블록의 끝을 쥐는 옮기기에서 블록이 탑 9 cm 옆에 놓인다 | 끝 쥐는 자리를 되풀이 계산하는 동안 어깨각이 바뀌어 손목 ±90° 접기가 뒤집혔다 → 반대 끝을 쥠 | 집기·놓기 그리퍼 yaw를 먼저 정하고 손목을 접지 않는다 (`arm_pick_node.end_grip`) |
| 112 | 다시 띄울 때마다 AMCL 위치가 엉망이 된다 | 끄는 스크립트가 AMCL·지도·상태 추정 노드를 끄지 않아 AMCL이 6개까지 쌓여 map TF를 여럿이 냈다 | `show_jenga.sh stop`이 모두 끈다. `ros2 node list | sort | uniq -c`로 겹침 확인 |
| 113 | TF로 읽은 map 자세가 몇 초씩 멈췄다 튄다 | `lookup_transform('map', 'base_footprint', Time())`은 두 변환이 **함께 있는 가장 최근 시각** — AMCL이 드물게 낸 map→odom 시각이다 | map→odom과 최신 odom을 따로 읽어 곱한다 |
| 114 | IMU로 읽은 몸 기울기가 롤·피치가 바뀌어 나온다 | IMU가 몸통에 yaw −90° 돌려 달려 있다 (공식 URDF imu_link) | 장착 yaw를 되돌린 뒤 롤·피치를 푼다. 걷고 나면 madgwick 기울기가 0.6°쯤 흘러, 서 있을 때 가속도 평균으로 잰다 (`scatter_task.accel_tilt`, 참값과 0.05° 안) |
| 115 | 작업 자세로 걸으면 odom이 거리를 0.78배로 센다 | 다리 오도메트리 미끄러짐 배율(0.68·0.51)을 기본 자세에서만 쟀다 | 자세마다 배율을 바꾼다 — 작업 자세 0.87·0.59 (`jenga_task.set_work_stance`) |
| 116 | 들고 온 블록이 기울거나 떨어지고, 놓을 때 아래층이 밀린다 | 시험 스크립트의 `kill %1`이 gazebo launch를 꺼 파지 보조 브리지(`grasp_bridge`)가 사라졌다 — 붙이기 메시지가 받는 쪽 없이 버려져 블록이 손가락 마찰로만 들렸다 | 스크립트에서 `kill %1`을 뺐다. `arm_pick_node.attach()`는 받는 쪽이 없으면 실패로 끝낸다 |
| 117 | 로봇 다리 사이에 블록이 박힌 채 걷는다 | 탑에 걸어 들어갔다: 오래 다녀오면 odom의 탑 자리가 20 cm 넘게 흘렀고, 길 찾기가 좁은 틈을 위해 장애물을 줄일 때 탑까지 줄였고, 시각 서보 걸음은 길 찾기 없이 걸었다. DART는 박힌 물체를 1 mm/s로만 밀어내 한번 박히면 그대로 남는다 | 탑 금지 구역 0.40 m는 줄이지 않는다. 서보 걸음마다 금지 구역을 본다. 탑 0.7 m 앞에서 탑을 다시 보고 들어간다 |
| 118 | 탑이 선 뒤 멀리서 본 빨간 네모가 20~45 cm·25° 틀린다 | 쌓인 탑이 네모의 먼 쪽 띠를 가린다 | 탑이 섰으면 멀리서는 탑(나무 덩어리)으로 위치만 고치고, 네모는 탑 앞 가까이서만 쓴다 |
| 119 | 자체 추정으로 한 번 다녀오면 탑 앞에서 방향이 늘 +5~9° 틀어져 있다 | EKF가 rf2o의 yaw rate를 섞었다. rf2o는 제자리 회전에서 −379°를 −115~−196°로 센다 (자이로 적분은 0.2° 안) — /odom 자세가 −360° 한 바퀴에 14° 덜 돌았다 | `ekf_legged.yaml`에서 rf2o 입력을 끄고 회전은 자이로만 (자이로 편향은 `imu_lowpass_node`가 멈춰 있을 때 뺀다). 한 바퀴 오차 0.01~0.18° |
| 120 | 마지막 블록을 둘러봐도 못 찾고 멈춘다 | 헛걸음한 자리를 기억해 둘러보기에서 빼는데, 그 헛걸음이 사실 진짜 블록을 다가가다 멀리 보기에서 놓친 것이었다 — 기억이 그 블록을 끝까지 가렸다 | 한 번 본 블록을 다가가다 놓치면 마지막으로 본 자리로 가서 관찰 자세로 본다. 둘러봐 아무것도 없으면 헛걸음 자리 후보도 다시 넣는다 |
| 121 | rf2o를 뺀 뒤 어떤 시뮬에선 방향이 일정하게 −0.09°/s로 흐른다 (27분에 −144°) | `imu_lowpass_node`가 "최근 100개가 **모든 축**에서 0.004 rad/s 안"일 때만 자이로 편향을 잡는데, 그 시뮬은 선 채로 x축만 0.025 rad/s 폭으로 흔들려 끝내 못 잡았다. rf2o가 섞여 있을 땐 일부 가려졌다 | 축마다 따로 잡는다 — z는 시작 직후 잡히고, 3분에 1.5° 안 |
| 122 | 팔 카메라가 가끔 한 색(218) 영상, 깊이 전부 −inf를 낸다 — 블록이 앞에 있는데 "없다", 탑 덩어리를 비스듬히선 못 본다 | 센서를 `depth_cam_link` 원점에 달았는데 그 원점이 하우징 **안**이고 메시가 5.8 mm 앞까지 나와 있다. 카메라 월드 요가 45°±9°(네 대각선, 방향의 약 20 %)일 때 앞판이 그려져 화면을 막았다. 같은 자세의 정적 카메라, 최소 월드, 그림자 끔으로는 재현 안 됨 — 로봇 자기 메시다 | 하우징 앞판 바깥(+7 mm)에 `depth_cam_lens` 링크를 두고 센서를 거기 단다. 영상 좌표 계산도 그 틀로 (`block_finder.CAMERA_FRAME`) |
| 123 | 놓았다던 블록이 손에 붙은 채 남아 다음 블록을 찾는 카메라를 가린다 | 블록 하나(jenga_7)의 떼기만 ROS → GZ 브리지에서 플러그인까지 가지 않았다 — 플러그인은 붙은 상태로 알고 있었고(다시 붙이기는 "이미 붙음"으로 무시), 그리퍼는 열려 있었다. GZ로 직접(`ign topic -p`) 보낸 떼기 한 번에 떨어졌다. 다른 블록·다른 시각에는 브리지가 정상 전달 | 붙이기·떼기를 GZ로 직접 보낸다 (0.9 s, `sim_services_node`). 2026-10-10에 같은 증상이 다시 나와(jenga_5), 플러그인 상태(`/rospider/<model>/state`, 브리지로 받음)가 바뀌었는지 보고 안 바뀌면 3번까지 다시 보낸다 (플러그인은 중복 요청을 무시) |
| 124 | 선 자세가 앞으로 0.7°, 옆으로 0.5° 기울고 발마다 파고드는 깊이가 다르다(−3.9~+0.4 mm) — 2D LiDAR 지도에 그대로 들어간다 | 정강이 충돌 메시를 2 %로 줄이면 발끝의 9 mm 고무 구가 다리마다 다르게 깎인다(다섯 다리 8~10 mm 짧아짐, RR은 0.6 mm) | `make_sim_urdf`가 원본 메시 끝 캡에 구를 맞춰 발끝 구 충돌을 더한다(줄인 메시는 그대로) (ADR-0011, 실험-0026). 재기: `tools/contact_probe.py` |

---

## 알아 둘 것

공식 URDF를 열어 보고 확인한 사실이다. 시뮬을 올리기 전에 알고 있어야 한다.

| 사실 | 영향 |
| --- | --- |
| `<gazebo>` 태그, 센서, 다리용 `ros2_control`이 **하나도 없다** | Gazebo에 그냥 띄우면 모델만 뜨고 아무것도 안 움직인다. 래퍼가 필요하다 |
| 공식 `ros2_control`은 팔 5축 + 그리퍼 1축짜리 `mock_components`뿐이다 | 다리 18축은 우리가 정의해야 한다 |
| 질량 합계가 1.662 kg이다. 공시는 3.2 kg("Product weight, Ultimate Kit") | 그대로 비교할 수 없다. URDF에는 **배터리·컨트롤러 링크가 없고**, 다리 서보 18개(HX-35H 52 g × 18 = 0.936 kg)보다 다리 전체 질량(0.424 kg)이 가볍다. 물리 결과를 실제 성능으로 말하면 안 된다 |
| 다리 관절 토크 상한이 1 N·m, 팔은 1000 N·m로 적혀 있다 | 형식적인 값이다. 조절이 필요하다 |
| 충돌 메시가 시각 메시와 같다. 삼각형 158만 개 | 물리 계산이 무겁다. 느리면 단순화해야 한다 |
| 메시 경로가 `package://`가 아니라 `file://` 절대경로다 | MuJoCo는 `file://`를 못 읽는다. 벗겨야 한다 |
| 공식 보행 코드 `kinematics.so`는 aarch64 전용 바이너리다 | x86에서 직접은 못 부르지만 ARM64 컨테이너(qemu)에서 돌려 TCP로 쓰면 된다. 초당 18,600회 나온다 |

---

## 관련 문서

- [환경 구축 가이드](SETUP.md) — 컨테이너 기본 사용법
- [05-simulation](../../../4-메모/05-simulation.md) — 시뮬레이터 선택 근거
- [QUICKSTART.md](../../../../QUICKSTART.md) — 빠른 시작
- [ws/src/README.md](../../../../ws/src/README.md) — 우리 패키지 목록과 인터페이스
- [ws/src/rospider_sim](../../../../ws/src/rospider_sim/README.md) — MuJoCo 도구 (보류)
