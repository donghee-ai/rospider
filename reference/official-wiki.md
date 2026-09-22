---
id: ref-official-wiki
title: 공식 위키
type: reference
status: active
updated: 2026-09-22
tags: [wiki, tutorial, source]
related: [index-reference, index-reproduce, doc-localization-plan, doc-findings]
---

# 공식 튜토리얼 위키

**번역과 재현의 기준은 Jetson Nano판이다.**

https://wiki.hiwonder.com/projects/ROSpider/en/jetson-nano-version/

| 확인 | 값 |
| --- | --- |
| 대상 환경 | 본문 명시 **"Ubuntu 22.04 and equipped with the ROS2 Humble"** |
| 지원 컨트롤러 | Jetson Nano, Orin Nano, Orin NX, Raspberry Pi 5 |
| 장 수 | **12** (부록 포함) |
| 조회일 | 2026-09-22 |

## 판 비교

컨트롤러별로 판이 나뉘어 있고 목차는 사실상 같다. 다만 **절 구성이 조금 다르다** —
1장이 Nano판은 9절, Orin판 집계는 8절이었다. 인용할 때 어느 판인지 밝힌다.

| 판 | 주소 | 위키가 명시한 Python |
| --- | --- | --- |
| **Jetson Nano (기준)** | https://wiki.hiwonder.com/projects/ROSpider/en/jetson-nano-version/ | 3.6 |
| Jetson Orin Nano | https://docs.hiwonder.com/projects/ROSpider/en/jetson-orin-nano-version/ | 3.10 |
| Raspberry Pi 5 | https://docs.hiwonder.com/projects/ROSpider/en/raspberrypi-5-version/ | 3.11 |

## 장 구성 (Nano판)

| 장 | 제목 | 재현 기록 |
| --- | --- | --- |
| 1 | ROSpider User Manual | [reproduce/](../reproduce/) |
| 2 | Motion Control Course | |
| 3 | LiDAR Course | |
| 4 | Camera Basic Course | |
| 5 | Mapping and Navigation Course | |
| 6 | ROS+OpenCV Course | |
| 7 | ROS + Machine Learning Course | |
| 8 | Robotic Arm Vision Applications | |
| 9 | Voice Control Course | |
| 10 | MoveIt & Gazebo Simulation | |
| 11 | Large AI Model Courses | |
| 12 | Appendix | |

### 1장 절 구성 (Nano판, 9절)

| 절 | 제목 |
| --- | --- |
| 1.1 | Product Introduction |
| 1.2 | Assembly and Wiring |
| 1.3 | Basic Robot Usage |
| 1.4 | Development Environment Setup |
| 1.5 | Quick Mapping and Navigation |
| 1.6 | ROS Usage Introduction |
| 1.7 | System Software Architecture |
| 1.8 | Hardware Introduction |
| 1.9 | Image Burning |

1장 첫 절 주소:
https://wiki.hiwonder.com/projects/ROSpider/en/jetson-nano-version/docs/1_ROSpider_User_Manual.html

## 분량 (Orin판 집계)

11장 73절 · 110,799단어 · 이미지 888 · 코드 블록 1,414.
장별 내역은 [docs/12-localization-plan](../docs/12-localization-plan.md).
**Nano판으로 다시 세어야 한다** — 판마다 절 구성이 다르다.

## 외부로 넘어가는 본문

| 장 | 넘어가는 곳 |
| --- | --- |
| 4장 (뎁스카메라) | https://wiki.hiwonder.com/projects/Aurora930-Pro/en/latest/index.html |

## 스냅샷

원문 보존은 `reference/snapshots/`에 받는다. **커밋하지 않는다** (`.gitignore`).
조회일을 폴더 이름에 넣는다: `reference/snapshots/wiki-2026-09-22/`.
