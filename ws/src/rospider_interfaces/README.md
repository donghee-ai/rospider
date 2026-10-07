---
id: pkg-interfaces
title: rospider_interfaces
type: package
status: active
updated: 2026-10-07
tags: [ros2, package, interfaces]
related: [index-packages, pkg-sim-client, pkg-gazebo, pkg-isaac, exp-0020]
---

# rospider_interfaces

메시지·서비스 정의만 있다 (ament_cmake). 다른 패키지끼리는 이것만 공유한다.

| 종류 | 이름 | 내용 | 쓰는 곳 |
| --- | --- | --- | --- |
| msg | `ModelPoses` | `header`, `string[] names`, `geometry_msgs/Pose[] poses` | `/sim/model_poses` (시뮬 백엔드 계약) |
| srv | `SetModelPose` | `name`, `pose` → `success`, `message` | `/sim/set_model_pose` (시험 배치 순간이동) |
| srv | `GraspAssist` | `model`, `attach` → `success`, `message` | `/sim/grasp_assist` (시뮬 파지 보조) |

셋 다 **시뮬 전용 계약**이다 — 실기체에는 없다. Isaac 브리지(Python 3.11)는 이 메시지를 못 써서
`rospider_isaac isaac_services_node`가 대신 낸다.

```bash
colcon build --packages-select rospider_interfaces   # --symlink-install 없이 (ament_cmake 파이썬 모듈)
ros2 interface show rospider_interfaces/srv/SetModelPose
```

## 상위

[../README.md](../README.md)
