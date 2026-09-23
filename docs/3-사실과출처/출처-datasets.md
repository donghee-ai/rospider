---
id: ref-datasets
title: 우리가 만든 자료
type: reference
status: active
updated: 2026-09-22
tags: [artifact, build, source]
related: [index-sources, doc-facts, guide-simulation-ko, pkg-sim]
---

# 우리가 만든 자료

**저장소에 커밋하지 않는 산출물.** 어디에 생기고 어떻게 다시 만드는지만 적는다.

| 산출물 | 위치 | 다시 만드는 법 |
| --- | --- | --- |
| 평탄화된 URDF | `ws/build/sim/rospider.urdf` | `xacro src/rospider_description/urdf/rospider.xacro > ...` |
| MJCF (MuJoCo) | `/tmp/rospider.mjcf` | `tools/make_mjcf.py` |
| USD (Isaac Sim) | `ws/build/sim/rospider.usd/` (18 MB 폴더) | `tools/make_usd.py` |
| SLAM 지도 | `ws/build/sim/warehouse_map.pgm` + `.yaml` | `ros2 run nav2_map_server map_saver_cli` |
| Gazebo Fuel 모델 캐시 | `ws/.gz_cache/` (51 MB) | 첫 실행 때 자동 내려받음 |

## 커밋하는 것

| 무엇 | 위치 |
| --- | --- |
| 화면 캡처 8장 | `docs/2-우리가한것/실행방법/images/` |
| 시뮬 패키지 | `ws/src/rospider_sim/` |

## 외부에서 가져다 쓰는 월드

| 월드 | 위치 | 비고 |
| --- | --- | --- |
| Nav2 창고 | `/opt/ros/jazzy/share/nav2_minimal_tb4_sim/worlds/warehouse.sdf` | ROS 설치에 포함. 모델은 Fuel에서 받음 |
| Nav2 디포 | 같은 폴더 `depot.sdf` | 아직 안 씀 |
