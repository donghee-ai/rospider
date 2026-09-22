---
id: doc-schema
title: 문서 스키마와 작성 규약
type: design
status: active
updated: 2026-09-22
tags: [convention, documentation, knowledge-graph]
related: [doc-conventions, index-root]
---

# 09. 문서 스키마와 작성 규약

모든 문서를 **노드**로, 문서 사이 참조를 **엣지**로 다룬다.
사람도 AI도 같은 규칙으로 읽고 쓴다.

핵심 원칙 세 개.

1. **모든 폴더에 `README.md`가 있다.** 그 폴더의 진입점이자 목차다
2. **모든 문서에 front matter가 있다.** 기계가 읽는 메타데이터
3. **연결은 `related`와 본문 링크 양쪽에 남긴다.** 한쪽만 있으면 추적이 끊긴다

---

## 1. Front matter

모든 `.md` 파일 맨 위에 YAML 블록을 둔다.

```yaml
---
id: doc-architecture
title: 시스템 구조
type: design
status: active
updated: 2026-09-18
tags: [control, arm, openclaw]
related: [doc-scenario, adr-0003, issue-0007]
---
```

### 필드

| 필드 | 필수 | 설명 |
| --- | --- | --- |
| `id` | 필수 | 전역 유일 식별자. 파일을 옮겨도 바뀌지 않음 |
| `title` | 필수 | 사람이 읽는 제목 |
| `type` | 필수 | 아래 표 참조 |
| `status` | 필수 | 아래 표 참조 |
| `updated` | 필수 | 마지막 의미 있는 수정일 `YYYY-MM-DD` |
| `tags` | 선택 | 검색용 키워드. 소문자 영문 |
| `related` | 선택 | 연결된 문서의 `id` 목록 |
| `supersedes` | 선택 | 이 문서가 대체한 문서 `id` |
| `owner` | 선택 | 담당자. 없으면 팀 공동 |

### type

| 값 | 무엇 |
| --- | --- |
| `index` | 폴더 진입점 README |
| `design` | 설계·조사 문서 |
| `decision` | ADR |
| `issue` | 미해결 이슈 |
| `postmortem` | 해결된 이슈 |
| `guide` | 실행 절차서 |
| `reference` | 목록, 링크 모음 |
| `log` | 원장, 변경 기록 |
| `package` | ROS 패키지 README |

### status

| 값 | 무엇 |
| --- | --- |
| `draft` | 작성 중. 신뢰하지 말 것 |
| `active` | 유효 |
| `blocked` | 막혀 있음 (issue 전용) |
| `resolved` | 해결됨 (postmortem 전용) |
| `superseded` | 다른 문서로 대체됨 |
| `archived` | 더는 유효하지 않으나 기록으로 보존 |

---

## 2. ID 규칙

| 접두 | 대상 | 예 |
| --- | --- | --- |
| `index-` | 폴더 README | `index-docs`, `index-issues` |
| `doc-` | 설계 문서 | `doc-architecture` |
| `adr-` | 결정 기록 | `adr-0002` |
| `issue-` | 이슈 | `issue-0007` |
| `guide-` | 가이드 | `guide-setup-ko` |
| `pkg-` | ROS 패키지 | `pkg-manipulation` |
| `rep-` | 공식 재현 기록 | `rep-1-1` (원문 절 번호) |
| `exp-` | 우리 실험 | `exp-0001` |
| `ref-` | 외부 자료 출처 | `ref-official-wiki` |
| `log-` | 원장 | `log-changelog` |

**ID는 한 번 정하면 바꾸지 않는다.** 파일명을 바꾸거나 폴더를 옮겨도
ID는 유지한다. `docs/issues/`에서 `docs/history/`로 옮길 때도 마찬가지다.

---

## 3. 본문 구조

Front matter 바로 아래에 `# 제목` 하나. `#`는 문서당 한 번만.

```markdown
---
(front matter)
---

# 제목

한 문단으로 이 문서가 무엇인지. 목적이 아니라 결론을 먼저.

---

## 첫 번째 절
```

### 작성 규칙

- 첫 문단은 **결론**. "이 문서는 ~를 설명한다" 같은 서론 금지
- 문장은 25단어 이내, 문단은 3문장 이내
- 숫자에는 단위를 붙인다
- 추측과 확인된 사실을 섞지 않는다. 추측이면 "추정"이라고 쓴다
- 외부 사실에는 링크를 단다
- 표와 코드 블록을 아끼지 말 것. 산문보다 빨리 읽힌다

---

## 4. 연결

### 두 곳에 남긴다

```yaml
related: [doc-scenario, adr-0003]
```

```markdown
정밀도 요구는 [03-scenario](03-scenario.md)를 참조한다.
```

`related`는 기계가 그래프를 만들 때 쓰고, 본문 링크는 사람이 따라갈 때 쓴다.
**둘 다 남긴다.**

### 링크는 상대 경로

```markdown
[04-architecture](04-architecture.md)          같은 폴더
[08-conventions](../08-conventions.md)         상위 폴더
[SETUP](../../guide/ko/SETUP.md)               다른 트리
```

절대 경로나 GitHub URL을 쓰지 않는다. 저장소를 로컬에서 읽을 때 깨진다.

---

## 5. 폴더별 규약

각 폴더 README에 상세가 있다. 여기는 요약이다.

| 폴더 | ID 접두 | type | 규약 |
| --- | --- | --- | --- |
| `/` | `index-root` | `index` | 전체 진입점. 모든 하위 폴더로 링크 |
| `docs/` | `doc-` | `design` | 번호 접두 `NN-이름.md`. 번호는 재사용 금지 |
| `docs/decisions/` | `adr-` | `decision` | `ADR-NNNN-제목.md`. 절대 삭제 금지 |
| `docs/issues/` | `issue-` | `issue` | `ISSUE-NNNN-제목.md`. 해결되면 `git mv` |
| `docs/history/` | `issue-` | `postmortem` | issues에서 옮겨옴. ID 유지 |
| `guide/` | `guide-` | `guide` | ko/en 쌍으로 유지. 한쪽만 고치지 않음 |
| `docker/` | `index-docker` | `index` | 컨테이너 구성 설명 |
| `ws/src/` | `pkg-` | `package` | 패키지마다 README. 토픽 입출력 명시 |

---

## 6. README는 목차이자 노드

폴더 README에는 반드시 아래가 들어간다.

1. Front matter (`type: index`)
2. 이 폴더가 무엇을 담는가 (한 문단)
3. **목록 표** — 하위 문서의 id, 제목, 상태
4. **작성 규약** — 이 폴더에 새 파일을 만들 때 지킬 것
5. 상위·형제 폴더로 가는 링크

**새 파일을 추가하면 폴더 README의 목록 표도 갱신한다.**
이게 그래프의 엣지다. 빠지면 그 문서는 고아가 된다.

---

## 7. AI가 읽을 때

[AGENTS.md](../AGENTS.md)가 기계 진입점이다. 탐색 순서는 이렇다.

```
AGENTS.md → README.md → 각 폴더 README → 개별 문서
```

AI가 문서를 고칠 때 지킬 것.

- `updated`를 갱신한다
- 새 문서를 만들면 폴더 README 표에 행을 추가한다
- `related`를 양방향으로 채운다 (A가 B를 참조하면 B에도 A를 추가)
- `id`는 절대 바꾸지 않는다
- 추측을 사실처럼 쓰지 않는다. 확인 못 한 것은 "미확인"으로 표시

---

## 8. 검증

`.github/workflows/checks.yml`이 PR마다 확인한다.

- 모든 `.md`에 front matter가 있는가
- `id`가 중복되지 않는가
- `related`에 적힌 `id`가 실제로 존재하는가
- 폴더에 `README.md`가 있는가

깨지면 PR이 실패한다. 경고가 아니라 실패다.
그래프가 끊기면 AI도 사람도 길을 잃는다.
