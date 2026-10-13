---
id: pkg-bringup
title: rospider_bringup
type: package
status: active
updated: 2026-10-12
tags: [ros2, package, bringup, launch]
related: [index-packages, pkg-gazebo, pkg-isaac, pkg-locomotion, pkg-navigation, exp-0017, doc-quickstart, issue-0006]
---

# rospider_bringup

**한 줄 기동**과 백엔드 계약 점검. launch만 있고 로직은 없다.

```bash
ros2 launch rospider_bringup sim.launch.py                                   # Gazebo, 방, 위치 추정
ros2 launch rospider_bringup sim.launch.py world:=tb3_house mode:=slam mapper:=cartographer x:=-1.0 y:=0.45
ros2 launch rospider_bringup sim.launch.py mode:=nav map:=<지도.yaml>
ros2 launch rospider_bringup sim.launch.py backend:=isaac                     # Isaac을 먼저 (isaac_sim.sh start)
ros2 run rospider_bringup contract_check --wait 60
```

| 인자 | 기본값 | 뜻 |
| --- | --- | --- |
| `backend` | `gazebo` | `gazebo` → `rospider_gazebo gazebo.launch.py`, `isaac` → `rospider_isaac isaac_control.launch.py` |
| `world` | `room` | `room`·`empty`·`terrain`·`tb3_house`·`aws_small_house` 또는 SDF 경로 (Gazebo만) |
| `mode` | `odom` | `none` 시뮬+보행 · `odom` + EKF · `slam` + SLAM · `nav` + AMCL·Nav2 |
| `mapper` | `toolbox` | `mode:=slam`일 때 `toolbox`(slam_toolbox, 공식과 같음) · `cartographer`(Cartographer 2D — 집 월드는 이것, 이슈-0006) |
| `gui`, `rviz` | false, false | Gazebo 창, RViz |
| `map` | `rospider_navigation/maps/room.yaml` | `mode:=nav` 지도 |
| `x`, `y`, `yaw` | 0 | 스폰 자리 (Gazebo) |

모든 백엔드에 보행 노드(`rospider_locomotion gait_node`, Isaac이면 `gait_isaac.yaml` 덧씀)가 함께 뜬다.
IK 서버(`docker compose up -d ik`)가 떠 있어야 걷는다.

## contract_check

백엔드가 계약(토픽 주기·`frame_id`·영상 크기·29축, 제어기 액션·궤적 토픽, `/sim/*` 서비스, 센서 TF)을 지키는지
본다. 주기는 **시뮬 시각**으로 판정한다 (벽시계 ÷ 실시간 계수). 계약 표는 [rospider_gazebo](../rospider_gazebo/README.md).

## 상위

[../README.md](../README.md)
