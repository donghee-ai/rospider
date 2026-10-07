---
id: pkg-moveit-config
title: rospider_moveit_config
type: package
status: active
updated: 2026-10-07
tags: [ros2, package, moveit, arm]
related: [index-packages, pkg-manipulation, pkg-sim-description, exp-0019]
---

# rospider_moveit_config

팔(5축) MoveIt 설정. 공식 `robot_moveit_config`(링크, 손대지 않음)를 옮기며 고쳤다 (회의 4-5).

| 공식 | 여기 | 왜 |
| --- | --- | --- |
| `trac_ik` | KDL (`position_only_ik: true`) | Humble 이미지에 trac_ik가 없다 |
| 제어기 arm·gripper·**leg** | **arm만** | `leg_controller`는 이름만 있고 정의가 없다. 그리퍼는 URDF mimic 때문에 MoveIt 궤적에 `r_joint` 하나만 담기는데 제어기는 손가락 6개를 받는다 → `arm_pick_node`가 맡는다 |
| 가상 관절 `world_feame`(오타) → base_footprint | 없음 | 걷는 로봇이라 월드에 고정하지 않는다. 계획 틀 = `base_footprint` |
| 공식 URDF | 시뮬 래퍼 xacro (`rospider_sim_description`) | 백엔드와 같은 모델 (렌즈 링크·질량·서보 한계) |

팔이 5축이라 MoveIt IK는 손끝 **위치**만 맞춘다. 손끝이 아래를 향해야 하는 집기는
`rospider_manipulation arm_ik`로 관절각을 풀고, MoveIt은 그 관절 목표까지 충돌 없는 길만 찾는다.

| 방향 | 이름 | 타입 |
| --- | --- | --- |
| 액션 서버 | `/move_action` | `moveit_msgs/action/MoveGroup` |
| 서비스 | `/check_state_validity`, `/plan_kinematic_path` … | moveit_msgs |
| 액션 호출 | `/arm_controller/follow_joint_trajectory` | FollowJointTrajectory |

```bash
ros2 launch rospider_bringup sim.launch.py               # 시뮬 백엔드 (Gazebo 또는 backend:=isaac)
ros2 launch rospider_moveit_config move_group.launch.py
ros2 run rospider_moveit_config moveit_check.py --count 10   # 무작위 10 + 집기 3, 계획·실행·오차
```

## 상위

[../README.md](../README.md)
