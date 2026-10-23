---
id: pkg-policy
title: rospider_policy
type: package
status: draft
updated: 2026-10-24
tags: [ros2, package, rl, locomotion, servo]
related: [index-official, pkg-virtual-hw, adr-0014, exp-0028, index-rl]
---

# rospider_policy

강화학습 보행 정책(ONNX, `rl/`에서 학습)을 공식 서보 토픽으로 돌리는 노드 하나. 관측은
실물이 재는 것만(IMU `/imu`, `/cmd_vel`, 관절 위치), 출력은 `/servo_controller`(ServosPosition,
펄스 — `servo_map.load_official`의 ID·방향·중심)로 50 Hz. 설계는 ADR-0014, 결과는 실험-0028.

| 명령 | 뜻 |
| --- | --- |
| `ros2 launch rospider_policy policy.launch.py onnx:=<policy.onnx> meta:=<policy_meta.json>` | 정책 실행 (기본: 관절 위치 = 마지막 명령) |
| `… joint_source:=readback` | `/joint_states`로 관절 위치를 관측 (되읽기 주기가 50 Hz를 받쳐 줄 때) |
| `ros2 param set /policy_runner enabled false` | 멈춤 (서보 명령을 안 보냄) |

- `policy_meta.json`은 `rl/scripts/export.py`가 ONNX 옆에 쓴다: 관절 순서·선 자세·행동 배율·
  사전 보행 상수. 관측 순서는 `rl/rospider_rl/env_cfg.py`의 `PolicyCfg`와 같다 (65차원).
- 사전 보행(`TripodPrior`)은 `rl/rospider_rl/gait.py`와 같은 식이다 — 바꾸면 둘 다.
- `onnxruntime`이 필요하다 (`pip install onnxruntime`; Pi 5는 aarch64 wheel).
- 실기체 전에 공식 스택 시뮬(가상 보드)에서 같은 노드로 돌려 본다. 팔은 보행 자세로 고정한다(ADR-0012).
