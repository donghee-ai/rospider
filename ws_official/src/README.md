---
id: index-official-src
title: ws_official/src/ — 패키지 목차
type: index
status: active
updated: 2026-10-23
tags: [workspace, official, packages]
related: [index-official, pkg-virtual-hw, pkg-sim-overlay, pkg-openclaw, pkg-mission, pkg-imu-calib-port]
---

# ws_official/src/ — 패키지 목차

공식 뼈대 스택의 소스 폴더다. 공식 패키지는 고치지 않고, 우리 것은 가상 하드웨어와 덧씌우기로만 둔다.

| 폴더 | 무엇 | 커밋 |
| --- | --- | --- |
| `hiwonder/` | 공식 패키지 25개 사본 (받는 법은 [../README.md](../README.md)) | 안 함 (.gitignore) |
| `external/` | 소스로 빌드하는 외부 패키지 (Vizanti·m-explore-ros2 등) | 안 함 |
| [`rospider_virtual_hw/`](rospider_virtual_hw/README.md) | 가상 하드웨어 셋(보드·LiDAR·카메라) + `.so` 가로채기 + 공용 토픽 이름(`topics.py`)·서보 표(`servo_map.py`) + 시험 도구 | 함 |
| [`rospider_sim_overlay/`](rospider_sim_overlay/README.md) | 덧씌우기 — 다리 오도메트리·EKF·Cartographer·다리 Nav2·`/cmd_vel` 중계·시뮬용 보행 모드 | 함 |
| [`imu_calib/`](imu_calib/README.md) | 공식 IMU 보정 노드 이식 | 함 |
| [`rospider_openclaw/`](rospider_openclaw/README.md) | OpenClaw 연결 — 이동·장소·의미 지도 노드, 콘솔(web), 스킬 | 함 |
| [`rospider_mission/`](rospider_mission/README.md) | 임무 — Step·Scenario·MissionContext·mission_director | 함 |
| [`rospider_policy/`](rospider_policy/README.md) | 강화학습 보행 정책(ONNX) 실행 — IMU·명령·관절만 관측, 공식 서보 토픽으로 50 Hz (rl/에서 학습) | 함 |

노드 이름은 공식 노드와 한 목록에 섞여 보이도록 공식 방식(접미 없음)을 따른다 — 규칙.md 3부 3절 예외 표.
