---
id: pkg-official-fixed-urdf
title: 공식 URDF 사본 — end_RM 발끝 원점 한 곳만 고친 것
type: reference
status: active
updated: 2026-10-15
tags: [simulation, urdf, official]
related: [issue-0008, adr-0010, pkg-sim-description]
---

# 공식 URDF 사본 (`official_fixed/`)

공식 `rospider_description/urdf/`(공식 저장소 커밋 `490080f`)의 `rospider.xacro`·`base.urdf.xacro`를 복사해 **딱 한 곳**만 고쳤다.
원본은 `ws_official/src/hiwonder/simulations/rospider_description/urdf/`에 그대로 있다(ADR-0010: 공식 파일은 안 고친다).

| 파일 | 바꾼 것 |
| --- | --- |
| `base.urdf.xacro` | RM 다리의 `origin_end`(발끝 `end_RM_joint` 원점) `0.1107 0.011377 0.016938` → `0.11519 0.009749 0.001189` — 정강이 원본 메시 끝 구(r 9 mm)의 중심, 다른 다섯 다리와 같은 자리 ([이슈-0008](../../../../../docs/5-막힌것/이슈-0008-공식URDF-end_RM-원점.md)) |
| `rospider.xacro` | `base.urdf.xacro` include를 이 폴더의 사본으로. 나머지 include(materials·inertial·lidar·imu·depth_camera·arm·gripper)는 공식 그대로 |

쓰는 곳: `urdf/rospider_sim.urdf.xacro`(시뮬 URDF), `rospider_sim_overlay/leg_odometry.py`(발끝 순기구학).
원본과 견주기: `diff <(xacro 원본/rospider.xacro) <(xacro 사본/rospider.xacro)` — `end_RM_joint`의 origin 한 줄만 다르다.
