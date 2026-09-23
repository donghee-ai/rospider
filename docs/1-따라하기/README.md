---
id: index-follow
title: 공식 튜토리얼 재현
type: index
status: active
updated: 2026-09-23
tags: [reproduce, wiki, tutorial, translation]
related: [index-docs, index-root, index-sources, ref-official-wiki, index-ours, doc-localization-plan, rep-template]
---

# 1. 공식 교재 따라하기

**공식 교재를 그대로 따라한 기록.** 이 폴더 내용이 곧 번역·영상의 원본이다. 여기 있는 것은 전부 공식 문서를 재현한 결과다.
우리가 따로 해 본 것은 [docs/2-우리가한것/](../2-우리가한것/)에 둔다. 섞지 않는다.

기준 문서는 **Jetson Nano판 위키**다 (Ubuntu 22.04 + ROS 2 Humble).
장·절 번호는 원문을 그대로 따른다.

- 원문: https://wiki.hiwonder.com/projects/ROSpider/en/jetson-nano-version/
- 장 구성과 링크: [docs/3-사실과출처/official-wiki](../3-사실과출처/출처-official-wiki.md)

## 파일 규칙

| 항목 | 규칙 |
| --- | --- |
| 파일 이름 | `ch01/1.1-product-introduction.md` — 원문 번호 + 영문 제목 슬러그 |
| `id` | `rep-1-1` 처럼 원문 번호 그대로 |
| 한 파일 | 원문 한 절 |
| 안에 담는 것 | 원문 링크, 필요 장비, 실행 명령, 실제 결과, 원문과 다른 점, 번역 초안 |

양식은 [TEMPLATE.md](양식.md)를 복사해서 쓴다.

## 진행 표

각 절의 상태를 여기서 한눈에 본다. 실기체가 없으면 `대기`다.

| 장 | 절 수 | 재현 | 번역 | 영상 | 비고 |
| --- | ---: | :---: | :---: | :---: | --- |
| 1. User Manual | 9 | 대기 | 대기 | 대기 | 실기체 필요 |
| 2. Motion Control | 22 | 대기 | 대기 | 대기 | 실기체 필요 |
| 3. LiDAR | 5 | 대기 | 대기 | 대기 | 실기체 필요 |
| 4. Camera Basic | 2 | 대기 | 대기 | 대기 | 본문이 외부 위키 |
| 5. Mapping & Navigation | 2 | 대기 | 대기 | 대기 | 실기체 필요 |
| 6. ROS + OpenCV | 10 | 대기 | 대기 | 대기 | |
| 7. ROS + Machine Learning | 3 | 대기 | 대기 | 대기 | |
| 8. Robotic Arm Vision | 9 | 대기 | 대기 | 대기 | |
| 9. Voice Control | 4 | 대기 | 대기 | 대기 | 음성 모듈 필요 |
| 10. MoveIt & Gazebo | 5 | 대기 | 대기 | 대기 | PC만으로 가능 |
| 11. Large AI Model | 3 | 대기 | 대기 | 대기 | 외부 API 필요 |
| 12. Appendix | 미확인 | 대기 | 대기 | 대기 | Nano판에만 확인됨 |

상태 값: `대기` → `진행` → `완료` → `검수완료`.

**절 수는 Orin판 기준으로 센 값이다** ([doc-localization-plan](../3-사실과출처/교재분석.md)).
Nano판 1장은 9절로 확인됐다(Orin판은 8절). 판마다 다를 수 있으므로 진행하면서 고친다.

## 상위

[../README.md](../README.md)
