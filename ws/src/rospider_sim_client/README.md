---
id: pkg-sim-client
title: rospider_sim_client
type: package
status: active
updated: 2026-10-07
tags: [ros2, package, simulation]
related: [index-packages, pkg-interfaces, pkg-gazebo, pkg-isaac, pkg-task, pkg-manipulation, pkg-perception]
---

# rospider_sim_client

시뮬 백엔드 계약(`/sim/*`)의 **이름과 클라이언트**. 시뮬레이터를 모른다 — Gazebo·Isaac 어느 쪽이든 같다.
채점·참값 판·진단·시험 배치에만 쓴다 (실기체에는 이 토픽·서비스가 없다).

| 모듈 | 무엇 |
| --- | --- |
| `sim_client` | `robot_state()` → (x, y, z, roll, pitch, yaw), `model_poses()` → {이름: (x, y, z, yaw)}, `set_pose(name, position, yaw)`, `grasp_assist(model, is_attached)`. 부른 **뒤에** 도착한 메시지를 돌려준다 |
| `contract` | 계약 토픽·서비스 이름, `pose_info_to_contract()` (백엔드 서비스 노드가 `/sim/pose_info` TFMessage를 계약 토픽으로 바꿀 때) |

| 방향 | 이름 | 타입 |
| --- | --- | --- |
| 구독 | `/sim/ground_truth` | `nav_msgs/Odometry` (world → base_footprint) |
| 구독 | `/sim/model_poses` | `rospider_interfaces/ModelPoses` |
| 서비스 호출 | `/sim/set_model_pose` | `rospider_interfaces/SetModelPose` |
| 서비스 호출 | `/sim/grasp_assist` | `rospider_interfaces/GraspAssist` |

```python
from rospider_sim_client.sim_client import robot_state, set_pose
set_pose('jenga_0', (0.4, 0.0, 0.0075), 0.5)
```

```bash
python3 -m rospider_sim_client.contract   # selftest
```

## 상위

[../README.md](../README.md)
