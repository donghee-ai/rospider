---
id: ref-official-wiki
title: 공식 위키
type: reference
status: active
updated: 2026-09-22
tags: [wiki, tutorial, source]
related: [index-reference, doc-localization-plan, doc-findings]
---

# 공식 튜토리얼 위키

컨트롤러별로 판이 나뉘어 있고 **목차는 사실상 같다**. 기준판은 Jetson Orin Nano다.

| 판 | 주소 |
| --- | --- |
| Jetson Orin Nano (기준) | https://docs.hiwonder.com/projects/ROSpider/en/jetson-orin-nano-version/ |
| Jetson Nano | https://docs.hiwonder.com/projects/ROSpider/en/jetson-nano-version/ |
| Raspberry Pi 5 | https://docs.hiwonder.com/projects/ROSpider/en/raspberrypi-5-version/ |

## 장 구성 (73절, 110,799단어)

| 장 | 제목 | 절 | 필요 하드웨어 |
| --- | --- | ---: | --- |
| 1 | User Manual | 8 | 본체 |
| 2 | Motion Control | 22 | 본체 |
| 3 | LiDAR | 5 | LiDAR |
| 4 | Camera Basic | 2 | 카메라 (본문은 외부 위키) |
| 5 | Mapping & Navigation | 2 | LiDAR |
| 6 | ROS + OpenCV | 10 | 카메라 |
| 7 | ROS + Machine Learning | 3 | 카메라 |
| 8 | Robotic Arm Vision | 9 | 팔, 뎁스카메라 |
| 9 | Voice Control | 4 | 음성 모듈 |
| 10 | MoveIt & Gazebo Simulation | 5 | PC (VM) |
| 11 | Large AI Model | 3 | 음성 모듈, 카메라, 외부 API |

장별 분량·이미지·코드 수는 [docs/12-localization-plan](../docs/12-localization-plan.md).

## 외부로 넘어가는 본문

| 장 | 넘어가는 곳 |
| --- | --- |
| 4장 (뎁스카메라) | https://wiki.hiwonder.com/projects/Aurora930-Pro/en/latest/index.html |

## 스냅샷

원문 보존은 `reference/`에 받는다. **저장소에 커밋하지 않는다** (`.gitignore`).
조회일을 폴더 이름에 넣는다: `reference/wiki-2026-09-22/`.
