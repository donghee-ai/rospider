---
id: pkg-locomotion
title: rospider_locomotion
type: package
status: active
updated: 2026-10-07
tags: [ros2, package, gait, locomotion]
related: [index-packages, exp-0016, exp-0017, pkg-bringup]
---

# rospider_locomotion

`/cmd_vel` → 다리 18축. 궤적은 **공식 `CmdVelGenerator`**(`controller/move.py`), IK는 공식 `kinematics.so`다 —
둘 다 ARM64 전용이라 IK 서버 컨테이너(`docker compose up -d ik`)에 TCP로 묻는다 ([실험-0016](../../../docs/2-우리가한것/실험-0016-공식보행궤적.md)).
실기체에서는 공식 `move_controller`가 이 자리를 맡는다.

## gait_node

| 방향 | 이름 | 타입 |
| --- | --- | --- |
| 구독 | `/cmd_vel` | `geometry_msgs/Twist` (공식 한계 vx ±0.12, vy ±0.10, wz ±0.6로 자름. 시간 초과 없음 — 공식과 같다) |
| 발행 | `/leg_controller/joint_trajectory` | `trajectory_msgs/JointTrajectory` (50 Hz) |
| 발행 | `/odom_gait` | `nav_msgs/Odometry` (다리 오도메트리 속도, EKF 입력) |

| 파라미터 (`config/gait.yaml`) | 기본값 | 뜻 |
| --- | --- | --- |
| `trajectory` | `official` | `official` = 공식 궤적, `ours` = 예전 자체 공식 (비교용) |
| `gait_type`, `cycle_seconds`, `step_height_mm` | 2, 1.0, 20.0 | 공식 `step_controller` 기본값 |
| `max_linear_x`, `max_linear_y`, `max_angular_z` | 0.12, 0.10, 0.6 | 공식 `move_controller` 한계 |
| `stance_feet_mm`, `crouch_mm` | 공식 `DEFAULT_POSE`, 0 | 서 있을 때 바꾸면 다리를 하나씩 옮긴다 |
| `odom_scale_x`, `odom_scale_y` | 0.83, 0.65 | 다리 오도메트리 미끄러짐 배율 (Gazebo, 0.027 m/s에서 실측 — 느릴수록 더 미끄러진다. Isaac은 `gait_isaac.yaml` 0.76, 0.65) |
| `ik_host`, `ik_port` | 127.0.0.1, 5599 | IK 서버 |

공식 궤적은 몸이 명령의 약 1.9배(앞뒤, Gazebo·제어기 열린 루프)로 걷는다 — 공시 30~50 mm/s에 맞추려면 0.027 m/s 근처를 쓴다 (실험-0016).

## 그 밖

| 이름 | 무엇 |
| --- | --- |
| `teleop_wasd_node` | WASD → `/cmd_vel` (`linear_speed` 기본은 `config/walk.yaml`, `angular_speed` 0.5) |
| `tools/ik_server.py` | IK 서버 (`{"legs": …}` → 관절각, `{"cmd_vel": …}` → 공식 궤적 한 주기). compose `ik` 서비스가 띄운다 |
| `config/gait_rough.yaml` | 험지 (발 45 mm, 주기 2.4 s) — 예전 궤적에서 잰 값 |
| `config/walk.yaml` | 걷기 기본 속도(직진·회전 명령). 여러 노드·도구가 `rospider_locomotion.walk.walk_speeds()`로 읽는 한 곳 |

```bash
ros2 run rospider_locomotion gait_node --ros-args --params-file \
  $(ros2 pkg prefix rospider_locomotion)/share/rospider_locomotion/config/gait.yaml -p use_sim_time:=true
ros2 run rospider_locomotion gait_node --selftest
```

## 상위

[../README.md](../README.md)
