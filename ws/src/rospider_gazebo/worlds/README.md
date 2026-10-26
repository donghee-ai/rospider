---
id: worlds-licenses
title: 월드 — 목록·출처·라이선스
type: index
status: active
updated: 2026-10-26
tags: [simulation, gazebo, license, slam]
related: [pkg-gazebo, pkg-navigation, exp-0018]
---

# worlds/ — 월드 목록·출처·라이선스

| 월드 | 출처 | 라이선스 | 우리가 바꾼 것 | 만드는 법 |
| --- | --- | --- | --- | --- |
| `rospider_room.sdf` | 직접 만듦 | 이 저장소 | — | 손으로 |
| `rospider_empty.sdf` | 직접 만듦 | 이 저장소 | — | 손으로 |
| `rospider_terrain.sdf` | 직접 만듦 (`tools/terrain_lanes.py`) | 이 저장소 | — | 손으로 + 도구 |
| `rospider_tb3_house.sdf` | [ROBOTIS turtlebot3_simulations](https://github.com/ROBOTIS-GIT/turtlebot3_simulations) `humble` 가지, `turtlebot3_gazebo/models/turtlebot3_house` | Apache-2.0 | 링크·안쪽 모델을 정적 상자·원기둥으로 풀어 씀, Classic 재질 → 색. **메시 가구 4종(Mailbox, first_2015_trash_can ×2, table_marble)은 Gazebo Fuel 모델이라 라이선스가 따로라 같은 자리 상자로 바꿈** (크기 눈대중) | `tools/import_tb3_house.py` |
| `rospider_stairs_house.sdf` | 직접 만듦 (`tools/make_house.py`) | 이 저장소 | — | 도구가 만든다, 손으로 고치지 않음. 2층 집: 거실·복도·방 + 직선 계단(치수는 도구 기본값 한 곳: 단 10 × 15 cm × 28 cm, 5단 뒤 참). 같은 기하를 `--usd`로 Isaac에도 (2026-10-26, 공개 집 월드엔 계단이 없어서) |
| `rospider_aws_small_house.sdf` | [AWS RoboMaker Small House](https://github.com/aws-robotics/aws-robomaker-small-house-world) `ros2` 가지 (2025-09 보관 저장소) | MIT-0 | 천장·바닥 메시를 뺌, 머리는 우리 것. 모델(83 MB)은 저장소에 넣지 않고 `model://`로 참조 | `tools/fetch_aws_small_house.sh` → `tools/import_aws_small_house.py` |

지도 정답:

| 파일 | 출처 | 라이선스 |
| --- | --- | --- |
| `rospider_navigation/maps/aws_small_house_reference.{pgm,yaml}` | AWS Small House `maps/turtlebot3_waffle_pi/map.*` 그대로 (지도 틀 = 월드 틀, 침대 위치로 확인) | MIT-0 |

- 머리(물리 250 Hz·시스템 플러그인·ogre2·해·바닥 평면)는 모두 `rospider_room.sdf`에서 가져온다
- 둘 다 무료 공개 저장소다. 과금이나 계정이 필요 없다
- Apache-2.0은 NOTICE가 있으면 함께 배포해야 한다 — turtlebot3_simulations에는 NOTICE 파일이 없다 (2026-10-07 확인)

## 상위

[../README.md](../README.md)
