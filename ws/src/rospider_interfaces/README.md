---
id: pkg-interfaces
title: rospider_interfaces
type: package
status: active
updated: 2026-10-23
tags: [ros2, package, interfaces]
related: [index-packages, pkg-sim-client, pkg-gazebo, pkg-isaac, exp-0020, pkg-interfaces-action]
---

# rospider_interfaces

메시지·서비스·액션 정의만 있다 (ament_cmake). 다른 패키지끼리는 이것만 공유한다.

| 종류 | 이름 | 내용 | 쓰는 곳 |
| --- | --- | --- | --- |
| msg | `ModelPoses` | `header`, `string[] names`, `geometry_msgs/Pose[] poses` | `/sim/model_poses` (시뮬 백엔드 계약) |
| srv | `SetModelPose` | `name`, `pose` → `success`, `message` | `/sim/set_model_pose` (시험 배치 순간이동) |
| srv | `GraspAssist` | `model`, `attach` → `success`, `message` | `/sim/grasp_assist` (시뮬 파지 보조) |
| srv | `FindBlocks` | `mode` (near·far·square), `move_arm`, `robot_pose`, `expected_yaw` → `blocks` (Pose2D[]), `layers` | `/perception/find_blocks` (`rospider_perception block_finder_node`) |
| action | `Pick` | `block` (Point), `yaw`, `robot_pose`, `model` → `success`, `message` | `/manipulation/pick` (`rospider_manipulation pick_server`) |
| action | `Place` | `place` (Point), `yaw`, `robot_pose`, `model` → `success`, `message` | `/manipulation/place` (같은 서버) |

위 셋(`ModelPoses`·`SetModelPose`·`GraspAssist`)은 **시뮬 전용 계약**이다 — 실기체에는 없다.
`FindBlocks`·`Pick`·`Place`는 시뮬·실기체 공통 (좌표는 `robot_pose`가 정한 틀, 실험-0020).
Isaac 브리지(Python 3.11)는 이 패키지의 메시지를 못 써서
`rospider_isaac isaac_services_node`가 대신 낸다.

```bash
colcon build --packages-select rospider_interfaces   # --symlink-install 없이 (ament_cmake 파이썬 모듈)
ros2 interface show rospider_interfaces/srv/SetModelPose
```

## 상위

[../README.md](../README.md)
