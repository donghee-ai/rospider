---
id: pkg-isaac
title: rospider_isaac
type: package
status: active
updated: 2026-10-12
tags: [ros2, package, isaac-sim, simulation]
related: [index-packages, exp-0017, adr-0008, pkg-gazebo, pkg-sim-description, pkg-bringup, issue-0005, pkg-interfaces, pkg-sim-client, exp-0023]
---

# rospider_isaac

Isaac Sim 6.1 백엔드 ([ADR-0008](../../../결정기록/ADR-0008-isaac-sim-61.md)). [rospider_gazebo](../rospider_gazebo/README.md)와 **같은 백엔드 계약**을 낸다
(계약 20/20, [실험-0017](../../../docs/2-우리가한것/실험-0017-아이작백엔드계약.md)).
Isaac은 별도 컨테이너(`rospider-isaac:humble`, Python 3.12)에서 돌고, ROS 쪽은 `rospider-dev`에서 돈다.

```
Isaac (tools/isaac_bridge.py) ⇄ /isaac_joint_states·/isaac_joint_commands ⇄ topic_based_ros2_control + 같은 제어기
                              → /clock /imu_corrected /scan_raw /depth_cam/* /sim/pose_info
                              ← /sim/isaac/set_pose·grasp → isaac_services_node → /sim/* 계약
```

| 파일 | 무엇 |
| --- | --- |
| `tools/isaac_sim.sh usd\|start\|drive\|stop\|status` | 시뮬 URDF → USD, Isaac 띄우기 (`HEADLESS=1`, `WORLD=room`), ROS 쪽 + WASD |
| `tools/isaac_bridge.py` | Isaac 안: 관절 입출력, IMU·라이다·RGB-D, 월드 SDF 상자, 순간이동, 파지 보조(고정 관절) |
| `tools/make_usd.py`, `tools/isaac_check.py` | URDF → USD (5.x·6.x), 서 있는지 점검 |
| `launch/isaac_control.launch.py` | robot_state_publisher, ros2_control_node(100 Hz, topic_based), 제어기 spawner, `isaac_services_node` |
| `rospider_isaac/isaac_services_node.py` | 표준 메시지 ↔ `/sim/*` 계약 (Isaac 3.12는 `rospider_interfaces`를 못 쓴다) |
| `config/isaac.yaml` | 물리 dt, 드라이브 게인, 바닥 마찰 |

## 실행

```bash
./ws/src/rospider_isaac/tools/isaac_sim.sh usd                # 처음·URDF를 바꾼 뒤
HEADLESS=1 ./ws/src/rospider_isaac/tools/isaac_sim.sh start
# rospider-dev 안
ros2 launch rospider_bringup sim.launch.py backend:=isaac
ros2 run rospider_bringup contract_check --wait 60
```

같은 `ROS_DOMAIN_ID`에 Gazebo를 함께 띄우지 않는다 (/clock·/joint_states가 섞인다).

## 알아 둘 것

- 실시간 계수 약 0.7 (카메라 렌더링). 모든 노드가 `use_sim_time`이다
- 같은 명령에 걷는 속도가 Gazebo와 다르다 (차이는 실험-0017) → `rospider_locomotion/config/gait_isaac.yaml` 배율
- SLAM(Cartographer)·Nav2는 Gazebo와 같은 설정으로 같은 수준이다 (실험-0023). 흩뿌린 젠가는 진행 중

## 상위

[../README.md](../README.md)
