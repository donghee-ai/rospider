---
id: index-docs
title: 설계 문서
type: index
status: active
updated: 2026-09-22
tags: [index, design]
related: [index-root, index-issues, index-history, doc-schema, doc-references, index-drafts, index-reproduce, index-experiments, index-reference]
---

# docs/

프로젝트 설계·조사 문서.

**여기에는 확정된 것만 둔다.** 확정 전 문서는 [drafts/](../drafts/)에 있다.

| 찾는 것 | 어디 |
| --- | --- |
| 확인한 사실 | [14-findings](14-findings.md) |
| 자료 출처 | [reference/](../reference/) |
| 공식 튜토리얼 재현 | [reproduce/](../reproduce/) |
| 우리가 해 본 것 | [experiments/](../experiments/) |
| 확정 전 설계·계획 | [drafts/](../drafts/) |

## 문서

| id | 문서 | 내용 | 상태 |
| --- | --- | --- | --- |
| `doc-overview` | [01-overview](01-overview.md) | 3대 과제, 범위, 확정·미정 사항 | active |
| `doc-hardware` | [02-hardware](02-hardware.md) | ROSpider 사양과 제약 | active |
| `doc-references` | [07-references](07-references.md) | 참고 저장소와 논문 | active |
| `doc-conventions` | [08-conventions](08-conventions.md) | 폴더·ROS 패키지 규칙 | active |
| `doc-schema` | [09-doc-schema](09-doc-schema.md) | 문서 스키마와 작성 규약 | active |
| `doc-kit-comparison` | [10-kit-comparison](10-kit-comparison.md) | 키트 4종 가격·구성, 문의 문안 | active |
| `doc-controller-comparison` | [11-controller-comparison](11-controller-comparison.md) | 컨트롤러 5종, 보유 Dev Kit 활용안 | active |
| `doc-localization-plan` | [12-localization-plan](12-localization-plan.md) | 튜토리얼 목차, 한국어화·영상 워크플로 | active |
| `doc-findings` | [14-findings](14-findings.md) | **확인한 사실만 모은 문서** (출처 포함) | active |

## 하위 폴더

| 폴더 | 무엇 |
| --- | --- |
| [decisions/](decisions/) | 왜 그렇게 정했나 (ADR) |  ← 저장소에 올리지 않음 (로컬 보관)
| [issues/](issues/) | 지금 안 되는 것 |
| [history/](history/) | 해결된 것 |

## 작성 규약

- 파일명은 `NN-이름.md`. 두 자리 번호 + 소문자 하이픈
- **번호는 재사용하지 않는다.** 문서를 폐기해도 번호는 비워 둔다
- `id`는 `doc-` 접두 + 번호 없는 이름 (`doc-architecture`).
  번호가 바뀌어도 id는 그대로
- `type: design`. 링크 모음이면 `reference`
- 새 문서를 추가하면 **위 표에 행을 추가한다**
- 문서 하나가 한 주제를 다룬다. 두 주제면 파일을 나눈다
- 첫 문단은 결론. "이 문서는 ~를 설명한다" 금지

폐기하는 문서는 지우지 않고 `status: archived`로 바꾸고 표에 남긴다.

## 상위

[../README.md](../README.md) · [../AGENTS.md](../AGENTS.md)
