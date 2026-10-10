---
id: doc-quickstart
title: 빠른 시작 — 설치에서 흩뿌린 젠가까지
type: guide
status: active
updated: 2026-10-10
tags: [guide, quickstart, simulation, ros2]
related: [index-root, index-packages, pkg-bringup, doc-environment, guide-simulation-ko]
---

# 빠른 시작

시뮬레이터에서 ROSpider를 띄워 걷게 하고, 흩뿌린 젠가 9개를 3층으로 쌓는 데까지.
자세한 설명은 [SIMULATION.md](docs/2-우리가한것/실행방법/ko/SIMULATION.md), 환경 사양은
[실행환경](docs/3-사실과출처/실행환경.md).

## 0. 준비 (한 번)

- Ubuntu 22.04/24.04 호스트, Docker + NVIDIA Container Toolkit, NVIDIA GPU (카메라 렌더링)
- 공식 저장소를 `ws/hiwonder_rospider/`에 받아 둔다 (URDF·IK `kinematics.so`. 커밋하지 않는다)

```bash
cd docker
./run.sh build          # rospider-dev:humble (ROS 2 Humble + Gazebo Fortress)
./run.sh up             # rospider-dev + rospider-ik (공식 IK 서버, ARM64 에뮬레이션)
./run.sh build-ws       # colcon build
```

## 1. 한 줄 기동 (컨테이너 안: `./run.sh shell`)

```bash
cd ~/ws && source install/setup.bash
ros2 launch rospider_bringup sim.launch.py gui:=true      # Gazebo 방 + 보행 + 위치 추정
```

다른 터미널에서:

```bash
ros2 run rospider_bringup contract_check --wait 60         # 백엔드 계약 20개 PASS를 본다
ros2 run rospider_locomotion teleop_wasd_node              # WASD로 걷기 (기본 속도: rospider_locomotion config/walk.yaml)
```

| 해 보기 | 명령 |
| --- | --- |
| SLAM (TB3 House) | `ros2 launch rospider_bringup sim.launch.py world:=tb3_house mode:=slam mapper:=cartographer x:=-1.0 y:=0.45` → `ros2 run rospider_navigation route_drive tb3_house --save ~/maps/tb3_house` |
| 지도로 자율주행 | `ros2 launch rospider_bringup sim.launch.py mode:=nav map:=<지도.yaml>` |
| 상태 추정 점검 | `ros2 run rospider_navigation odom_check` |

## 2. 흩뿌린 젠가 (참값 없이: EKF + 카메라)

방 월드(`world:=room`, 기본)를 띄운 상태에서:

```bash
ros2 run rospider_task scatter_task scatter --seed 2 --pose odom   # 블록 9개를 흩뿌리고 탑 자리를 놓는다
ros2 run rospider_task scatter_task run --scan camera --pose odom  # 둘러보기 → 찾기 → 집기 → 쌓기 (약 20분)
ros2 run rospider_task scatter_task check                          # 블록마다 정답과의 차이
```

## 3. Isaac Sim 백엔드 (선택)

같은 ROS 쪽을 Isaac에 붙인다. 이미지는 30 GB가 넘는다.

```bash
./docker/run.sh isaac-build
./ws/src/rospider_isaac/tools/isaac_sim.sh usd            # 시뮬 URDF → USD
HEADLESS=1 ./ws/src/rospider_isaac/tools/isaac_sim.sh start
# 컨테이너 안 (Gazebo는 꺼 둔다 — 같은 ROS_DOMAIN_ID)
ros2 launch rospider_bringup sim.launch.py backend:=isaac
ros2 run rospider_bringup contract_check --wait 60
```

## 막히면

| 증상 | 볼 곳 |
| --- | --- |
| 로봇이 서 있기만 한다 | IK 서버: `docker ps | grep rospider-ik`, `docker compose up -d ik` |
| 마지막 명령으로 계속 걷는다 | 공식과 같다 (시간 초과 없음). `ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist '{}'` |
| 카메라 영상이 한 색 | ogre2·GPU 확인 ([SIMULATION.md](docs/2-우리가한것/실행방법/ko/SIMULATION.md) 막힌 곳) |
| 그 밖 | [docs/5-막힌것](docs/5-막힌것/README.md) |

패키지별 인터페이스는 [ws/src/README.md](ws/src/README.md).
