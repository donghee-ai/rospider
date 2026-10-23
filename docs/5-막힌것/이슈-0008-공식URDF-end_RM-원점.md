---
id: issue-0008
title: 공식 URDF의 end_RM(오른가운데 발끝) 기준점이 다른 다리와 15.7 mm 어긋남 — 우리 다리 오도메트리에만 들어간다
type: postmortem
status: resolved
updated: 2026-10-15
tags: [issue, official, urdf, odometry]
related: [index-blocked, exp-0026, adr-0011, pkg-virtual-hw, pkg-official-fixed-urdf]
---

# ISSUE-0008. 공식 URDF의 `end_RM` 기준점 어긋남

- 상태: **해결** (2026-10-15) — 공식 파일은 그대로 두고, 한 줄만 고친 **사본**을 우리 패키지에 둔다
- 발견: 2026-10-15 (실험-0026 바닥 접점 조사 중)
- 영역: official / urdf / odometry
- 관련: [실험-0026](../2-우리가한것/실험-0026-말로시키기.md), ADR-0011

## 증상

공식 `rospider_description` URDF에서 발끝 링크 `end_*`는 정강이 `tibla_*` 끝에 고정 관절로 붙인 기준점이다.
다섯 다리는 원점이 정강이 틀 (0.1152, ∓0.0097, ≈0.001) m로 정강이 메시 끝 고무 구(r 9.0 mm)의 중심과 일치하는데,
**`end_RM`만 (0.1107, 0.0114, 0.0169)** — 15.7 mm(주로 z) 어긋나 있다.

## 원인

CAD 내보내기에서부터다. `urdf/rospider_description.csv`(SolidWorks 내보내기)의 `end_RM` 행이
(−0.07618, −0.00701, −0.01650)로 다른 다리 (−0.08067, ∓0.00537, −0.00075)와 다르다. 메시·관성(`tibla_RM` 행)은
`tibla_RF`와 같다 — 부품은 같고 **좌표계를 찍은 자리만** 다르다. 우리 변환(`make_sim_urdf`)과 무관하다.

## 영향

- 공식 보행·IK: 없음. `kinematics/config.py`와 `.so`는 다리 길이를 다리별로 두지 않고 `end_*` 틀을 쓰지 않는다
- TF·RViz: RM 발끝 표시가 16 mm 어긋난다
- 우리 `rospider_sim_overlay/leg_odometry.py`: 공식 URDF `base_footprint → end_*` 순기구학으로 발끝을 펴므로 RM 발끝이 그만큼 틀린다.
  디딤 판정(가장 낮은 발 기준 띠 6 mm)과 2D 강체 맞춤에 들어간다. 실측 영향은 아직 안 쟀다(10-15 SLAM 판 오도메트리 거리 비 0.998)
- 실물: 기준점 표시 문제라 실물 부품이 어긋났을 가능성은 낮다. 실물 다리별 편차는 서보 영점 편차(공식 deviation 보정)의 몫

## 해결

사용자 결정(10-15): "딱 필요한 부분만, 원본과 사본을 같이 둔다". 공식 `rospider.xacro`·`base.urdf.xacro`를
`ws/src/rospider_sim_description/urdf/official_fixed/`에 복사하고 **`end_RM` 원점 한 줄**만 `0.11519 0.009749 0.001189`(메시 캡 중심)로 바꿨다
(그 폴더 README에 바꾼 줄·출처). 시뮬 xacro(`rospider_sim.urdf.xacro`)와 `leg_odometry`가 사본을 읽고, 공식 패키지는 손대지 않는다(ADR-0010).
펼친 결과를 원본과 diff하면 `end_RM_joint`의 origin 한 줄만 다르다. 공식 쪽엔 그 밖에 `end_*` 링크가 정강이 메시·질량을 한 번 더 담는 것(실험-0012)이 있고, 이것은 `make_sim_urdf`가 이미 지운다.

## 확인

```bash
diff <(xacro $(ros2 pkg prefix rospider_description)/share/rospider_description/urdf/rospider.xacro) \
     <(xacro $(ros2 pkg prefix rospider_sim_description)/share/rospider_sim_description/urdf/official_fixed/rospider.xacro)
```

## 재현

```bash
# 공식 xacro를 편 URDF의 end_*_joint 원점 비교 (컨테이너)
ros2 param get /sim_robot_state_publisher robot_description | grep -A2 'end_RM_joint\|end_RF_joint'
grep '^end_' ws_official/src/hiwonder/simulations/rospider_description/urdf/rospider_description.csv | cut -d, -f1-4
```
