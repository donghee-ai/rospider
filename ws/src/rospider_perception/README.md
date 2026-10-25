---
id: pkg-perception
title: rospider_perception
type: package
status: active
updated: 2026-10-25
tags: [ros2, package]
related: [index-packages, pkg-sim-client, pkg-task, exp-0009, exp-0015, pkg-sim, exp-0019, exp-0020, adr-0017]
---

# rospider_perception

팔 카메라(Aurora930 Pro 사양 640×400, 수평 73.8°) **컬러 영상**으로 블록과 탑 자리(빨간 테이프 네모)를 찾는다.
깊이는 0.3 m 안이 안 나와 쓰지 않는다 ([실험-0009](../../../docs/2-우리가한것/실험-0009-카메라로찾아집기.md)).

| 함수 (`block_finder.py`) | 무엇 |
| --- | --- |
| `capture(pose)` | 영상 한 장 + 내부 파라미터 + 카메라 → 월드 (TF `base_footprint` → `depth_cam_lens`). `pose`를 주면 그 틀(odom)로 |
| `find_blocks` | 관찰 자세(앞 0.09~0.34 m)에서 블록 중심·yaw·층 |
| `coarse_blocks` | 멀리 보는 자세(바닥 0.39~2.2 m)에서 블록 대략 자리 — 둘러보기·시각 서보용 |
| `square_pose` | 빨간 네모 중심·방향 (탑 앞 자리) |
| `stair_finder.py` | 깊이 영상 → 몸 앞 높이 지도 → 첫 단의 거리·높이·모서리 각 (`Step`). `python3 -m rospider_perception.stair_finder`로 합성 자기 시험 (ADR-0017) |

```bash
ros2 run rospider_perception block_finder --truth --save /tmp/view.png   # 지금 팔 자세에서 찾기 + 참값 비교
ros2 run rospider_perception block_finder --selftest
ros2 run rospider_perception stair_finder_node --once   # 앞 단 거리·높이·각 한 번 (ADR-0017)
ros2 run rospider_perception stair_approach --backoff 0.5 --go 12   # 단에 직각 맞춤 → 물러남 → 정책으로 전진 (정책 노드 필요)
# 공식 스택(ws_official)에서는 카메라 틀을 공식 이름으로 (x 앞 틀, 실험-0027)
ros2 run rospider_perception block_finder --truth --camera-frame depth_cam_link
ros2 run rospider_perception block_finder --far   # 멀리 보기 (coarse_blocks, 둘러보기용)
ros2 run rospider_perception block_finder --square 0 --truth   # 빨간 네모(탑 자리), 예상 방향 0°
ros2 run rospider_perception block_finder --pose odom           # 로봇 자세를 /odom으로 (결과도 odom 틀)
```

시뮬 참값은 비교에만 쓴다 (`rospider_sim_client.sim_client`). 지금은 작업 패키지가 이 모듈을 **라이브러리로 직접 부른다** —
규칙상 서비스로 바꿔야 한다 ([ws/src/README.md](../README.md)).

## 상위

[../README.md](../README.md)
