---
id: doc-overview
title: 프로젝트 개요
type: design
status: active
updated: 2026-09-19
tags: [scope, requirements]
related: [doc-hardware, doc-scenario, doc-roadmap, adr-0001, adr-0004, doc-localization-plan]
---

# 01. 프로젝트 개요

## 목적

명기팀은 Hiwonder ROSpider 공식 자료로 **교육자료**를 만들어 포스코이엔씨에 제공한다.
과제는 세 가지다 ([ADR-0004](decisions/ADR-0004-education-materials-pivot.md)).

| # | 과제 | 끝나는 모습 |
| --- | --- | --- |
| 1 | **따라하기** | 공식 튜토리얼 전 절을 실기체에서 실행하고 결과를 기록 |
| 2 | **한국어화** | 검증한 절을 한국어 문서로 옮김 |
| 3 | **강의 영상** | 한국어 문서로 강의 영상 제작 |

튜토리얼 목차와 작업 순서는 [12-localization-plan](12-localization-plan.md).

## 범위

### 하는 것

- 공식 위키 11장의 실행 검증, 번역, 영상 제작
- 키트·컨트롤러 선택 근거 제공 ([10](10-kit-comparison.md), [11](11-controller-comparison.md))
- 따라하다 막힌 문제의 기록 ([issues/](issues/))

### 하지 않는 것

- **용접** — [ADR-0001](decisions/ADR-0001-pick-and-place-scope.md)
- **시뮬레이션 개발** — 송연이팀 담당
- 공식 자료에 없는 새 기능 개발

### 검토했던 안

- **젠가 3×3 3층 적층 자율 데모** — 팔로 흩어진 블록을 집어 쌓는 개념 실증.
  ADR-0004로 확정 목표에서 뺐다. 설계 기록은 [03-scenario](03-scenario.md),
  [04-architecture](04-architecture.md), [05-simulation](05-simulation.md)에 남아 있다

## 확정 사항

| 항목 | 내용 |
| --- | --- |
| 플랫폼 | Hiwonder ROSpider (헥사포드 18DOF + 팔 6DOF, 그리퍼 포함) |
| 원문 | [ROSpider 위키](https://docs.hiwonder.com/projects/ROSpider/en/jetson-orin-nano-version/) 11장 73절 |
| 제공 대상 | 포스코이엔씨 |
| 보유 장비 | Jetson Orin Nano Developer Kit 2대 |
| 라이센스 | 기존 기재는 "내부용, 전면 허용". 외부 제공하는 교육자료에도 해당하는지 미확인. 원문 번역·영상화 허락도 미확인 |

## 미정 사항

| 항목 | 누가 정하나 | 비고 |
| --- | --- | --- |
| 키트 등급 | 9/22 미팅 | 권고 Ultimate ([10](10-kit-comparison.md)) |
| 컨트롤러 | 9/22 미팅 | 권고 Without Controller + 보유 Dev Kit ([11](11-controller-comparison.md)) |
| 로봇 대수·도착일 | 로보시지 | 기존에 들은 도착일은 10월 2주차 |
| 결과물 형식·납기 | 포스코이엔씨 / 로보시지 | 미확인 |
| 원문 번역·영상화 허락 | Hiwonder | 문의 문안은 [10](10-kit-comparison.md) 7절 |

## 역할

| 팀 | 담당 |
| --- | --- |
| 명기팀 | 따라하기, 한국어화, 강의 영상 |
| 송연이팀 | 시뮬레이션 |

## 산출물

1. 절별 실행 검증 기록
2. 한국어 튜토리얼 문서와 용어집
3. 강의 영상과 한국어 자막
4. 조사 문서 (본 문서 세트)
