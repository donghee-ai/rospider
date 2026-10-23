---
id: pkg-sim-description
title: rospider_sim_description
type: package
status: active
updated: 2026-10-23
tags: [ros2, package, urdf, simulation]
related: [index-packages, doc-urdf-changes, pkg-gazebo, pkg-isaac, doc-tf-check]
---

# rospider_sim_description

시뮬용 로봇 모델 — **모든 백엔드가 같은 시뮬 URDF**를 쓴다. 공식 `rospider_description`은 고치지 않고
래퍼 xacro로 감싼 뒤 펼친 결과를 고친다. 무엇을 왜 바꿨는지는 [URDF수정기록](../../../docs/2-우리가한것/URDF수정기록.md).

| 파일 | 무엇 |
| --- | --- |
| `urdf/rospider_sim.urdf.xacro` | 공식 xacro + 렌즈 링크·센서(라이다 500빔, IMU, RGB-D 640×400 73.8° 12 Hz)·파지 보조·ros2_control. `backend:=gazebo\|isaac`은 하드웨어 플러그인만 바꾼다 (`gz_ros2_control` / `topic_based_ros2_control`) |
| `config/ros2_controllers.yaml` | leg(18)·arm(5)·gripper(6) JointTrajectoryController(`open_loop_control: true`) + joint_state_broadcaster. 두 백엔드 공통 |
| `config/stance.yaml` | 처음 서 있는 관절각 (coxa 0, femur −0.9, tibia 0.7) |
| `config/finger_boxes.yaml` | 바깥 손가락 충돌 상자 16 + 원기둥 2 |

| 실행파일 | 무엇 |
| --- | --- |
| `make_sim_urdf <xacro> [xacro 인자]` | xacro를 펼쳐 충돌 메시 삼각형 줄이기, 겹친 발 충돌 제거, 손가락 도형, `hardware.apply()` → stdout. launch의 `robot_description`이 이것이다 |
| `make_sim_urdf <xacro> --arm-fixed [자세]` | 팔·집게를 공식 팔 자세(기본 보행 자세 '앞 보기', `rospider_virtual_hw/servo_map.py` ARM_POSES)에서 고정 관절로 바꾼 18자유도 URDF — 강화학습·MuJoCo·Isaac Lab용. ws_official이 source돼 있어야 한다 (ADR-0012) |
| `hardware` | 관절별 실제 서보 한계·질량 (3.2 kg) |
| `finger_boxes`, `gripper_geometry`, `servo_locate` | 손가락 도형 만들기, 그리퍼 간격, CAD 메시에서 서보 찾기 |

```bash
ros2 run rospider_sim_description make_sim_urdf \
  $(ros2 pkg prefix rospider_sim_description)/share/rospider_sim_description/urdf/rospider_sim.urdf.xacro \
  backend:=gazebo > /tmp/sim.urdf
```

## 상위

[../README.md](../README.md)
