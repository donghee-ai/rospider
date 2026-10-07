---
id: pkg-manipulation
title: rospider_manipulation
type: package
status: active
updated: 2026-10-07
tags: [ros2, package]
related: [index-packages, pkg-sim-client, pkg-task, exp-0004, exp-0008, pkg-sim, exp-0019, exp-0020]
---

# rospider_manipulation

팔(5축 + 그리퍼): IK와 블록 집기·놓기·밀기. 파지 보조(`attach`·`detach`)만 시뮬 장치다.

| 파일 | 무엇 |
| --- | --- |
| `arm_ik.py` | 해석해(평면 3링크 + 어깨 yaw + 손목) + URDF 순기구학 보정 ([실험-0004](../../../docs/2-우리가한것/실험-0004-팔IK와파지.md)) |
| `arm_pick_node.py` | 블록 하나를 집어 옮긴다 (13단계, 옆 이동은 안전 높이에서, 선택으로 밀어 붙이기) |

```bash
ros2 run rospider_manipulation arm_pick_node --ros-args -p use_sim_time:=true -p target:="[...]" -p place:="[...]"
ros2 run rospider_manipulation arm_pick_node --selftest
```

## arm_pick_node

- 구독: `/odom` (nav_msgs/Odometry, `use_odom:=true`일 때), `/joint_states` (쥠 판정)
- 발행: `/arm_controller/joint_trajectory`, `/gripper_controller/joint_trajectory`
  (trajectory_msgs/JointTrajectory)
- 서비스 호출: `/sim/grasp_assist` (rospider_interfaces/GraspAssist, 파지 보조 — 시뮬 백엔드 계약. `grasp_model`이 비면 부르지 않는다 = 실기체)

| 이름 | 기본값 | 뜻 |
| --- | --- | --- |
| `target`, `place` | — | 집을 곳·놓을 곳 블록 중심 (월드, m) |
| `target_yaw`, `place_yaw` | 0.0 | 블록 긴 축 yaw (rad). 손목으로 맞춘다 |
| `robot_xy`, `robot_yaw`, `use_odom` | [0, 0], 0, true | 로봇 위치·방향을 직접 주거나 `/odom`에서 |
| `base_height` | −0.048 | 서 있을 때 base_footprint 높이 (m, 공식 기본 자세) |
| `tool_offset` | 0.082 | 손바닥 → 손가락 패드 (m) |
| `grasp_height` | 0.019 | 잡을 때 공구점을 블록 중심 위 (m). 닫힌 손끝이 블록 바닥 3.5 mm 위 |
| `grip_open`, `grip_close`, `release_open` | 0.2, −0.25, −0.16 | 그리퍼 열기(44 mm)·닫기·놓기 명령. 표면 값은 `ros2 run rospider_sim_description gripper_geometry` |
| `hold_margin` | 0.01 | 쥠 판정 — 안쪽 손가락 관절이 명령보다 덜 닫힌 양(rad)이 이보다 커야 파지 보조를 붙인다 |
| `safe_height` | 0.08 | 옆으로 옮길 때 올리는 높이 (m) |
| `push`, `push_from`, `push_to`, `push_height` | false, —, —, 0.012 | 놓은 뒤 밀기. 미는 **손가락 면**의 시작·끝 (월드) |
| `grasp_model` | `jenga_1` | 파지 보조 대상 (빈 문자열이면 파지 보조 없음) |
| `use_sim_time` | false | 켜면 단계 사이를 시뮬 시계로 기다린다 (Gazebo에서 켤 것 — [이슈-0003](../../../docs/5-막힌것/이슈-0003-손가락-접촉이-시뮬을-느리게.md)) |
| `stage` | `all` | `pick`은 집어 들고 멈춘다, `place`는 든 채로 시작해 놓는다 (들고 걸어가려고 나눈다) |
| `place_robot` | [0.0] | `pick`일 때 놓을 때의 로봇 자세 (x, y, yaw) — 손끝각·쥐는 쪽을 그 자세 기준으로 |
| `move_seconds`, `step_pause` | 2.5, 0.5 | 팔 한 동작 시간, 동작 사이 더 기다리는 시간 (s) |
| `start_wait` | 1.0 | `run()` 시작 때 `/clock`·관절 상태를 받으며 기다리는 시간 (s) |

`ros2 run`으로 한 번 쓰고 끝내도 되고, 한 번 띄워 두고 계속 써도 된다: 파라미터를 바꾼 뒤
`load_parameters()` → `run(target, place)`. `use_odom`은 띄울 때만 본다.
[`rospider_task`](../rospider_task/README.md) `scatter_task`의 `arm()`이 이렇게 쓴다 (매번 기본값 + 이번 인자로 전부 다시 써서 이전 값이 남지 않게).

## 상위

[../README.md](../README.md)
