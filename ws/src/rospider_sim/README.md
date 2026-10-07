---
id: pkg-sim
title: rospider_sim
type: package
status: active
updated: 2026-10-07
tags: [simulation, mujoco, calibration]
related: [index-packages, guide-simulation-ko, guide-simulation-en, doc-simulation, exp-0015, pkg-manipulation, pkg-perception, pkg-task, doc-urdf-changes]
---

# rospider_sim

**보조 도구만** 남은 패키지 (ROS 노드 없음). 예전에 여기 있던 것은 역할별 패키지로 나뉘었다
(ADR-0007, 2026-10):

| 옮겨 간 것 | 패키지 |
| --- | --- |
| URDF 래퍼 xacro, `make_sim_urdf`·`hardware`·손가락 도형, ros2_control 설정 | `rospider_sim_description` |
| 월드, `gazebo.launch.py`, `imu_lowpass_node`, 시뮬 서비스(참값·순간이동·파지 보조), 험지 시험 | `rospider_gazebo` |
| USD 변환, Isaac 브리지·점검·실행 스크립트 | `rospider_isaac` |
| `gait_node`, `teleop_wasd_node`, IK 서버, `gait*.yaml` | `rospider_locomotion` |
| 위치 추정·SLAM·Nav2 launch와 설정, 지도, `odom_check`·`map_check` | `rospider_navigation` |
| 시뮬 참값 읽기 (`sim_truth` → `sim_client`) | `rospider_sim_client` |
| 한 줄 기동 `sim.launch.py`, 백엔드 계약 점검 | `rospider_bringup` |

## 도구 (`tools/`, 파일로 돌린다)

| 파일 | 무엇 |
| --- | --- |
| `make_mjcf.py` · `mj_check.py` · `mj_view.py` · `mj_teleop.py` | MuJoCo: 변환·점검·뷰어·ROS 연결 (**보류** — ADR-0007) |
| `calibrate_signs.py` · `calibrate_arm.py` | 공식 IK ↔ URDF 관절 부호 맞춤 |
| `config/mujoco.yaml` | MuJoCo 도구 설정 (ROS 파라미터 파일 아님) |

절차는 [COMMANDS.md](../../../docs/2-우리가한것/실행방법/ko/COMMANDS.md).

## 코드 규칙

RobosEasy 컨벤션 ([규칙.md](../../../규칙.md) 3부). 검사: `python3 .github/scripts/check_style.py`

## 상위

[../README.md](../README.md)
