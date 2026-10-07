---
id: pkg-task
title: rospider_task
type: package
status: active
updated: 2026-10-07
tags: [ros2, package]
related: [index-packages, pkg-sim-client, pkg-manipulation, pkg-perception, exp-0008, exp-0009, exp-0015, pkg-sim, exp-0020]
---

# rospider_task

작업 순서만 담는다: 바닥 젠가 3층, 카메라로 찾아 집기, 흩뿌린 블록을 찾아 와 쌓기.

| 실행파일 | 무엇 | 기록 |
| --- | --- | --- |
| `jenga_task` | 가지런한 공급 더미 두 곳 → 탑 3층 (`setup`·`build`·`check`) | [실험-0008](../../../docs/2-우리가한것/실험-0008-바닥젠가3층.md) |
| `vision_pick` | 관찰 자세 → 블록 찾기 → 옮기기 (위치를 주지 않음) | [실험-0009](../../../docs/2-우리가한것/실험-0009-카메라로찾아집기.md) |
| `scatter_task` | 흩뿌린 9개를 둘러봐 찾고 걸어가 집어 와 3층 (`scatter`·`run`·`check`). `--pose odom`이면 로봇 자세도 참값 없이 | [실험-0015](../../../docs/2-우리가한것/실험-0015-흩뿌린젠가.md) |

```bash
# 컨테이너 안. Gazebo + gait_node (+ 참값 없이면 localization.launch.py) 를 먼저 띄운다
ros2 run rospider_task scatter_task scatter --seed 2 --pose odom
ros2 run rospider_task scatter_task run --scan camera --pose odom
ros2 run rospider_task scatter_task check
```

- 팔은 [`rospider_manipulation`](../rospider_manipulation/README.md)의 `ArmPickNode`를 `scatter_task`가 **한 번 띄워 계속 쓴다**
  (`jenga_task`·`vision_pick`은 단계마다 `ros2 run`)
- 블록 찾기는 [`rospider_perception`](../rospider_perception/README.md)을 라이브러리로 부른다 — 규칙(스킬은 토픽·서비스로)과
  다르다. 서비스·액션(`rospider_interfaces`)으로 바꾸는 것이 남은 일이다
- 시뮬 참값은 채점·`--pose truth`·`[진단]` 줄에만 (`rospider_sim_client.sim_client`)

## 상위

[../README.md](../README.md)
