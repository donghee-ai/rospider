---
id: index-decisions
title: 결정 기록 (ADR)
type: index
status: active
updated: 2026-09-20
tags: [index, adr, decision]
related: [index-docs, doc-conventions, log-changelog, adr-template]
---

# docs/decisions/

"왜 그렇게 했나"를 남긴다. **나중에 누가 뒤집으려 할 때 근거가 된다.**

CHANGELOG는 "무엇이 바뀌었나"를, 여기는 "왜 그렇게 정했나"를 담당한다.

## 목록

| id | 제목 | 상태 | 날짜 |
| --- | --- | --- | --- |
| `adr-0001` | [태스크를 픽앤플레이스로 한정](ADR-0001-pick-and-place-scope.md) | 채택 | 2026-09-18 |
| `adr-0002` | [Gazebo를 1순위 시뮬레이터로](ADR-0002-gazebo-first.md) | 채택 | 2026-09-18 |
| `adr-0003` | [VeriGraph 기반 플래닝 보류](ADR-0003-defer-verigraph.md) | 채택 | 2026-09-18 |
| `adr-0004` | [방향 전환: 개념 실증 데모 → 교육자료 제작](ADR-0004-education-materials-pivot.md) | 채택 | 2026-09-19 |
| `adr-0005` | [개발 컨테이너를 ROS 2 Jazzy로](ADR-0005-jazzy-dev-container.md) | 채택 | 2026-09-20 |

## ADR을 쓰는 기준

- 되돌리기 비용이 큰 선택
- 대안이 둘 이상 있었고 하나를 골랐다
- 나중에 "왜 이렇게 했지"라는 질문이 나올 것 같다

일상적인 구현 선택까지 쓰지 않는다. 한 달에 두세 개면 적당하다.

## 작성 규약

- 파일명은 `ADR-NNNN-짧은-영문-제목.md`. 번호는 4자리 순번, 재사용 금지
- `id`는 `adr-NNNN`
- 절 구성은 **맥락 / 결정 / 근거 / 결과** 네 개 고정
- `## 결과`에 **포기한 것과 감수하는 것**을 반드시 적는다.
  장점만 적힌 ADR은 쓸모가 없다
- 상태는 `채택` / `보류` / `폐기` / `대체됨(ADR-NNNN)`
- **한 번 쓴 ADR은 절대 삭제하지 않는다.** 뒤집힌 결정도 상태만 바꿔 남긴다
- 대체될 때는 새 ADR의 front matter에 `supersedes: [adr-NNNN]`을 넣는다
- 새 ADR을 만들면 위 목록 표에 행을 추가한다

템플릿: [TEMPLATE.md](TEMPLATE.md)

## 상위

[../README.md](../README.md)
