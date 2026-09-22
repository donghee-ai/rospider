---
id: adr-0004
title: 방향 전환 - 개념 실증 데모에서 교육자료 제작으로
type: decision
status: active
updated: 2026-09-19
tags: [scope, education, localization]
related: [doc-overview, doc-roadmap, doc-scenario, doc-kit-comparison, doc-controller-comparison, doc-localization-plan, adr-0001, adr-0002, adr-0003]
---

# ADR-0004. 방향 전환: 개념 실증 데모 → 교육자료 제작

- 상태: 채택
- 날짜: 2026-09-19
- 관련: ADR-0001, ADR-0002, ADR-0003

## 맥락

처음 목표는 고객사 경영진 대상 개념 실증 데모였다. 헥사포드 위의 팔로 젠가 블록을
3×3 3층으로 쌓는 파이프라인을 시뮬레이션부터 만들 계획이었다
([03-scenario](../03-scenario.md), 커밋 `e7ff7ae`의 [06-roadmap](../06-roadmap.md)).

2026-09-19에 팀 방향이 바뀌었다고 전달받았다. 결정 회의의 일시·참석자·배경 설명은
이 저장소에 기록이 없다. 회의록이 생기면 여기에 링크한다.

## 결정

우리 팀의 과제를 아래 세 가지로 바꾼다. 결과물은 고객사에 제공한다.

1. **따라하기**: ROSpider 공식 자료를 전부 실제로 실행해 본다
2. **한국어화**: 검증한 자료를 한국어로 옮긴다
3. **강의 영상**: 한국어 자료로 강의 영상을 만든다

- 젠가 적층은 확정 목표가 아니다. 검토했던 안으로 남긴다
- 시뮬레이션은 다른 팀이 맡는다
- 컨트롤러는 미확정이다. 우리 팀은 Jetson Orin Nano Developer Kit 2대를 보유하고 있다

## 근거

- 전달받은 팀 역할 분담을 따른다. 결정 자체의 이유는 위 맥락대로 미기록이다
- 따라할 대상이 분명하다. 공식 위키가 11장 73절로 정리돼 있다
  ([12-localization-plan](../12-localization-plan.md))
- 교육용 키트라 공식 자료가 판매 구성과 맞물려 있다. 구매 결정이 곧 강의 범위를 정한다
  ([10-kit-comparison](../10-kit-comparison.md))

## 결과

**포기하는 것**

- 젠가 3층 적층 데모와 그 성공 기준 설계
- 팔 IK 직접 구현, 파지·배치 파이프라인, 오픈클로 상위 제어
- 우리 팀 주도의 Gazebo·MuJoCo 작업

**감수하는 것**

- 우리 산출물의 가치가 원문 품질과 Hiwonder의 허락에 묶인다. 번역·영상화 허락은 미확인이다
- 원문이 갱신되면 번역과 영상도 따라 고쳐야 한다
- 키트 등급에 따라 따라할 수 없는 절이 생긴다

**다른 ADR에 미치는 영향**

- [ADR-0001](ADR-0001-pick-and-place-scope.md): "용접은 범위 밖"은 그대로 유효하다
- [ADR-0002](ADR-0002-gazebo-first.md), [ADR-0003](ADR-0003-defer-verigraph.md): 젠가 데모를 전제로 한 결정이다.
  우리 팀 범위에서는 효력이 없다. 상태 변경은 다른 팀과 협의한 뒤 한다
- 03~05번 설계 문서는 젠가 데모 기준으로 쓰였다. 갱신하지 않았고 검토했던 안의 기록으로 남는다
