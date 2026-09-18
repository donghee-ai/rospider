---
id: index-claude
title: Claude Code 진입점
type: index
status: active
updated: 2026-09-18
tags: [agent, claude-code]
related: [index-agents, index-root, doc-schema, doc-conventions]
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
- `related`는 양방향으로 채운다
- `id`는 절대 바꾸지 않는다
- 기능 추가·제거는 `CHANGELOG.md`의 `[Unreleased]`에 한 줄
- 설계 판단은 `docs/decisions/`에 ADR
- 한 시간 이상 걸린 문제는 `docs/issues/`에 기록

## 커밋 전

```bash
python3 .github/scripts/check_graph.py
```

오류가 나오면 고치고 커밋한다.

## 확인 안 된 것을 사실처럼 쓰지 말 것

현재 미확인: URDF 파일 실물 유무, Kit 등급, 팔 페이로드·리치 실측값,
공식 저장소의 실제 패키지 이름과 경로.

가이드와 문서에 적힌 경로·패키지명은 **실물 확인 전 추정치**다.
실제로 열어본 뒤 고치고, 고쳤다는 사실을 `CHANGELOG.md`에 남긴다.
