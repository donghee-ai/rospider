---
id: index-official
title: 공식 뼈대 스택 (ws_official)
type: index
status: active
updated: 2026-10-23
tags: [official, simulation, virtual-hardware, workspace]
related: [index-root, ref-repositories, index-packages, doc-tf-check, doc-hardware, exp-0024, pkg-virtual-hw, pkg-imu-calib-port, pkg-sim-overlay, guide-official-commands, pkg-openclaw, pkg-mission, index-official-src]
---

# ws_official — 공식 스택을 뼈대로 시뮬에서 돌린다

Hiwonder 공식 ROSpider 패키지(공식 저장소 `src/` 25개)를 **고치지 않고** 시뮬레이터 위에서 돌리는
작업 공간이다. 실물과 다른 것은 **하드웨어 드라이버 셋과 aarch64 바이너리**뿐이게 한다.
우리가 만든 것(예전 스택 `ws/`)은 시뮬에서 더 나은 결과가 확인된 것만 골라 이 위에 얹는다 —
공식 파일은 그대로 두고 launch 인자로 켜는 덧씌우기 ([rospider_sim_overlay](src/rospider_sim_overlay/README.md)).

예전 스택(`ws/`)과의 관계: 시뮬 세계(월드·충돌·서보 한계·센서 사양)는 `ws/`의
`rospider_gazebo`·`rospider_sim_description`을 그대로 쓴다. 로봇 소프트웨어는 전부 공식이다.

## 원칙

- 공식 파이썬·launch·설정 파일은 손대지 않는다. 사본(`src/hiwonder/`)은 git에 넣지 않는다 (AGENTS.md 7절)
- 실물 이미지의 배치를 따른다: `need_compile=False`, 설정은 `/home/ubuntu/ros2_ws/src/…`에서 읽음
  (컨테이너가 사본을 그 경로에 붙인다), 모든 공식 노드는 `use_sim_time` 없이 시스템 시각
- 실물에 없는 것은 지어내지 않는다 (배터리·서보 전압·온도 등은 비워 둔다)
- 공식 자료끼리 다르면 실제로 로봇을 움직이는 쪽을 따르고 아래 표에 남긴다

## 바꿔 끼운 것

| 실물 | 여기 | 어디 |
| --- | --- | --- |
| STM32 보드 (`/dev/rrc`, 공식 SDK `Board`) | 시뮬 보드 — 공식 `ros_robot_controller` 노드는 그대로, 안의 `Board` 클래스만 | [sim_board.py](src/rospider_virtual_hw/rospider_virtual_hw/sim_board.py) |
| LD19 드라이버 (`ldlidar_stl_ros2`) | 같은 배열 모양 (0~2π, 뒤 120~240° NaN) | [ld19_sim.py](src/rospider_virtual_hw/rospider_virtual_hw/ld19_sim.py) |
| Aurora930 드라이버 | 같은 토픽·형식 (깊이 16UC1 mm) | [aurora_sim.py](src/rospider_virtual_hw/rospider_virtual_hw/aurora_sim.py) |
| aarch64 `.so` 셋 (다리 IK, 팔 FK·IK) | 같은 `.so`를 ARM64 컨테이너(qemu)에서 실행, 호출만 넘김 | [so_hook.py](src/rospider_virtual_hw/rospider_virtual_hw/so_hook.py), [so_server.py](src/rospider_virtual_hw/tools/so_server.py) |
| `imu_calib apply_calib` (공식 이미지의 ROS 2 포트, 비공개) | 원본 dpkoch/imu_calib 계산으로 다시 쓴 것 | [src/imu_calib/](src/imu_calib/README.md) |

자세한 것은 패키지 README [rospider_virtual_hw](src/rospider_virtual_hw/README.md).

## 폴더

| 경로 | 무엇 | git |
| --- | --- | --- |
| `src/hiwonder/` | 공식 저장소 `src/` 사본 ([출처-repositories](../docs/3-사실과출처/출처-repositories.md)) | 안 넣음 |
| `src/rospider_virtual_hw/` | 가상 하드웨어·launch·시험 도구 (`tools/` 목록은 그 README) | 넣음 |
| `src/imu_calib/` | `apply_calib` 대역 | 넣음 |
| `src/rospider_sim_overlay/` | 공식 위에 얹는 우리 설정 (시뮬에서 더 나은 것만, launch 인자로) — [README](src/rospider_sim_overlay/README.md) | 넣음 |
| `src/rospider_mission/` | 시나리오(임무)를 단계 객체로 정의하고 `mission_director` 노드가 자동 또는 대화(OpenClaw)로 실행 — [README](src/rospider_mission/README.md) | 넣음 |
| `src/rospider_openclaw/` | OpenClaw 에이전트 연결 — Hiwonder/OpenClaw 노드·스킬을 ROSpider 토픽으로 옮긴 것 (말로 시키기 2층) — [README](src/rospider_openclaw/README.md) | 넣음 |
| `build/` `install/` `log/`, `maps_*` | 빌드 산출물, 시험 지도 | 안 넣음 |
| `src/external/` | 소스로 빌드하는 외부 패키지 — `m-explore-ros2`(프런티어 탐색 `explore_lite`, BSD, `git clone --depth 1 https://github.com/robo-friends/m-explore-ros2.git`), `vizanti`(브라우저 지도·조이스틱·목표 찍기, BSD-3, `ros2` 가지 2023-08, 우리 손질: rosbridge 지연 매개변수를 실수로·`?layout=` 미리 배치 `presets/rospider.json` — 콘솔 지도 탭이 iframe으로 씀) | 안 넣음 |
| `compare/` | 공정 비교 판 결과 — 지도·로그·오도메트리 CSV·기록(bag) (실험-0025, `tools/compare.sh`) | 안 넣음 |

## 띄우기

**명령 전체(화면·센서·TF·오도메트리·지도·길찾기·팔·앱)는 [COMMANDS.md](COMMANDS.md).** 아래는 최소한.

```bash
cd docker && ./run.sh official-build    # 처음 한 번: 공식 이미지 (개발 이미지 + mediapipe·scipy·onnxruntime·xvfb·cartographer)
./run.sh official                       # 컨테이너 rospider-official + rospider-official-so (ARM64 .so 서버)
# (컨테이너 안)
source ~/ws/install/setup.bash && cd ~/ws_official && colcon build --symlink-install --packages-skip xf_mic_asr_offline
source install/setup.bash
T=src/rospider_virtual_hw/tools
$T/stack.sh world                       # 시뮬 세계 (world:=room|terrain|tb3_house, x:= y:=)
$T/stack.sh robot                       # 공식 로봇 스택 (공식 slam/launch/include/robot.launch.py 대역)
python3 $T/walk_check.py --vx 0.05      # 공식 /controller/cmd_vel로 걷기, 참값으로 재기
$T/stack.sh stop

# 우리 덧씌우기를 얹을 때 (공식 EKF를 끄고 덧씌우기가 다시 띄운다)
$T/stack.sh robot official_ekf:=false
ros2 launch rospider_sim_overlay overlay.launch.py odom:=cmd slam:=cartographer
```

시험 절차 스크립트(공식 SLAM·Nav2, 덧씌우기 SLAM·Nav2, 균형)는 `src/rospider_virtual_hw/tools/*.sh`.
공식 예제 점검은 `src/rospider_virtual_hw/tools/features_test.sh` (LiDAR 앱 셋·춤 셋·비전 예제 넷).

도메인은 `ROS_DOMAIN_ID=17`(예전 스택과 섞이지 않게), 공식 launch가 읽는 환경변수는
`docker/docker-compose.yml` `official` 서비스에 있다.

## 공식 자료에서 찾은 문제

공식 코드를 고치지 않고 돌리면서 드러난 것. 실물에서 같은지는 미확인이다.

| 무엇 | 어디 | 여기서 어떻게 |
| --- | --- | --- |
| `need_compile=True`면 `get_package_share_directory`를 import 없이 불러 죽는다 | `servo_controller/launch/servo_controller.launch.py` | 실물 배치(`False`)로 돈다 |
| 우가운데 coxa(ID 12) 방향이 `config.py`(−1)와 `servo_controller.yaml`(+1)에서 다르다 | 두 설정 | 다리는 보행에 쓰는 `config.py`를 따른다. **공식 `/joint_states`·TF의 RM 다리는 거울처럼 뒤집혀 나온다** — 걷는 동안 RM 디딤 발끝만 앞으로 갔다 (실험-0024). 다리 오도메트리는 그래서 TF 대신 서보 펄스를 `config.py` 부호로 편다 |
| 보드 노드가 SDK에 없는 `bus_servo_read_voltage`·`bus_servo_read_torque`를 부른다 | `ros_robot_controller_node.py` | 고치지 않음 (그 요청은 실물처럼 AttributeError) |
| `config.py`에 다른 제품의 머리 PWM 서보 항목 | `kinematics/config.py` | 다리 항목만 읽는다 |
| 시작 동작 그룹(`.d6a`)이 저장소에 없다 → `init_pose`가 자세를 못 잡는다 | `/home/ubuntu/software/actionset_editor` | 첫 걷기에서 공식 기본 자세로 선다 |
| `oled_show`가 Jetson 전용 파일을 읽다 죽는다 | `/proc/device-tree/serial-number` | 실물 전용, 그대로 둠 |
| `imu_calib` ROS 2 포트가 저장소에 없고, 공개 포트(Nathan85001)는 공식 보정 파일 키(`SM`·`bias`)를 못 읽는다 | `peripherals/config/imu_calib.yaml` | `src/imu_calib/`로 원본 계산을 다시 씀 |
| **색 변환 BGR/RGB 뒤바뀜**: `track_and_grab`이 BGR 영상을 `COLOR_RGB2LAB`로 바꾼다 (대형 모델 `navigation_transport/automatic_pick`도 `bgr8`로 받아 `RGB2LAB`). 같은 `lab_config.yaml`을 쓰는 물체 추적·라인 추종·`color_detect`·example `automatic_pick`은 맞게 바꾼다 | `example/rgbd_example/include/track_and_grab.py` 52행 | 같은 빨간 블록 영상에서 공식 방식 0화소, 맞는 방식 1794화소 — 시뮬에서 `track_and_grab`이 블록을 못 찾는다 (실험-0024). 실물에서도 색 값과 어긋날 것으로 본다 (미확인) |
| 색 값 파일 `lab_config.yaml`이 저장소에 없다 (Hiwonder lab_tool로 현장에서 만든다) | `/home/ubuntu/software/lab_tool/` | 시뮬 조명에서 잰 시뮬판 `rospider_virtual_hw/config/lab_tool/lab_config.yaml`을 그 경로에 붙인다 (`tools/lab_measure.py`) |
| 공식 팔 IK의 링크 길이 모델과 공식 URDF가 다르다 (같은 펄스에서 손끝 변위가 약 20% 차이) | `arm_kinematics/transform.py` ↔ `arm.urdf.xacro` | 측정값은 [실험-0024](../docs/2-우리가한것/실험-0024-공식스택시뮬.md). 어느 쪽이 실물인지는 팔 실측 필요 |

## 시험 결과

[실험-0024](../docs/2-우리가한것/실험-0024-공식스택시뮬.md).

## 상위

[../README.md](../README.md) · [../AGENTS.md](../AGENTS.md)
