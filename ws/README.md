---
id: index-ws
title: ws/ — 예전 스택 작업 공간
type: index
status: active
updated: 2026-10-23
tags: [workspace, ros2, legacy]
related: [index-root, index-packages, index-official]
---

# ws/ — 예전 스택 작업 공간

우리가 처음 만든 ROS 2 작업 공간이다. 지금 주 작업 공간은 [ws_official/](../ws_official/README.md)(공식 뼈대 스택)이고,
여기 패키지 중 시뮬 설명·월드·길찾기·보행(`rospider_sim_description`·`rospider_gazebo`·`rospider_navigation`·`rospider_locomotion`·`rospider_sim_client`)은 ws_official이 빌려 쓴다.

| 폴더 | 무엇 |
| --- | --- |
| [src/](src/README.md) | ROS 2 패키지 목차 (상태 표 포함) |
| `build/` `install/` `log/` | colcon 산출물 — git 밖 |
| `compare_old/` | 예전 스택의 공정 비교 결과 — git 밖, 만드는 스크립트는 `ws_official/src/rospider_virtual_hw/tools/compare_old.sh` |
| `.gz_cache/` | Gazebo Fuel 모델 캐시 — git 밖 |

빌드: `cd ~/ws && colcon build --symlink-install` (컨테이너 안). ws_official보다 먼저 빌드한다.
`ws/` → `ws_legacy/` 재편은 [src/README.md](src/README.md)에 적힌 대로 ADR로 미룬다.
