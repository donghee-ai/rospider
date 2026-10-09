---
id: index-claude
title: Claude Code 진입점
type: index
status: active
updated: 2026-10-10
tags: [agent, claude-code]
related: [index-agents, index-root, doc-rules, doc-rules]
---

# CLAUDE.md

**[AGENTS.md](AGENTS.md)를 먼저 읽을 것.** 프로젝트 맥락, 확정된 사실,
탐색 순서, 금지 사항이 모두 거기 있다.

## 세션 시작 시

1. `AGENTS.md` 읽기
2. 작업할 영역의 폴더 `README.md` 읽기
3. 관련 문서를 `related` 체인을 따라 읽기

## 작업 중 지킬 것

- 문서를 고치면 front matter의 `updated`를 갱신한다
- 새 문서를 만들면 해당 폴더 `README.md`의 목록 표에 행을 추가한다
- `related`는 한 방향만 적는다 — 새 문서·고친 문서에서 근거가 된 문서 쪽으로. 상대 문서는 고치지 않는다
- 숫자·경로 같은 사실은 한 곳에만 둔다 (코드·yaml, 또는 문서 하나). 다른 문서는 값을 다시 적지 말고 위치를 가리킨다. 실험 기록(`실험-*`)은 그날 잰 값이라 예외
- 여러 노드가 쓰는 값은 공용 설정 한 곳에서 읽는다. 노드마다 상수로 다시 적지 않는다
- `id`는 절대 바꾸지 않는다
- 기능 추가·제거는 `CHANGELOG.md`의 `[Unreleased]`에 한 줄
- 설계 판단은 `결정기록/`에 ADR
- 한 시간 이상 걸린 문제는 `docs/5-막힌것/`에 기록

## 커밋 전

```bash
python3 .github/scripts/check_graph.py
python3 .github/scripts/check_links.py
```

오류가 나오면 고치고 커밋한다.

- 커밋 메시지는 `Tag: 한줄 설명` (`Add:` `Fix:` `Improve:` `Docs:` …). 1 커밋 = 1 목적 — [CONTRIBUTING.md](CONTRIBUTING.md)
- 작업은 `feature/*`에서, PR 대상은 `develop`
- Python은 [규칙.md](규칙.md) 3부 (탭 들여쓰기, 80자). `python3 .github/scripts/check_style.py`

## 확인 안 된 것을 사실처럼 쓰지 말 것

현재 미확인: Kit 등급, 팔 페이로드·리치 실측값 (전체 목록은 AGENTS.md 4절).
공식 저장소의 URDF·패키지 이름·경로는 실물 확인함 — `docs/3-사실과출처/출처-repositories.md`.

그 표 밖의 경로·패키지명은 **실물 확인 전 추정치**다.
실제로 열어본 뒤 고치고, 고쳤다는 사실을 `CHANGELOG.md`에 남긴다.
