---
id: index-issues
title: 알려진 이슈
type: index
status: active
updated: 2026-09-18
tags: [index, issue, troubleshooting]
related: [index-docs, index-history, doc-conventions, doc-schema, issue-template]
---

# docs/issues/

지금 안 되거나 우회하고 있는 문제들. 해결되면 [../history/](../history/)로 옮긴다.

> **GitHub Issues와 역할이 다르다.** GitHub Issues는 "누가 언제까지 할 일"을
> 다루는 작업 추적이고, 여기는 "왜 안 되고 어떻게 고쳤나"를 남기는 지식 기록이다.

## 목록

| id | 제목 | 상태 | 영역 | 발견 |
| --- | --- | --- | --- | --- |
| — | 아직 없음 | — | — | — |

## 파일을 만드는 기준

하나라도 해당하면 만든다.

- 원인을 찾는 데 한 시간 이상 걸렸다
- 다른 사람이 똑같이 겪을 것 같다
- 해결 못 했고 우회하고 있다
- 하드웨어나 외부 라이브러리 쪽 제약이다

단순 버그, 오타, 기능 요청은 GitHub Issues에서 끝낸다.
**여기에 사소한 것까지 쌓으면 금방 썩는다.**

## 작성 규약

- 파일명은 `ISSUE-NNNN-짧은-영문-제목.md`. 번호는 4자리 순번
- `id`는 `issue-NNNN`. GitHub 이슈 번호와 별개다
- `type: issue`, `status`는 `blocked` 또는 `draft`
- 영역 태그: `simulation` / `hardware` / `perception` / `manipulation` /
  `navigation` / `infra` / `docs`
- **원인이 미확인이면 "미확인"이라고 쓴다.** 추측을 원인처럼 적지 않는다
- 재현 명령을 반드시 넣는다. 없으면 남이 확인할 수 없다
- 새 파일을 만들면 위 목록 표에 행을 추가한다

템플릿: [TEMPLATE.md](TEMPLATE.md)

## 해결되면

```bash
git mv docs/issues/ISSUE-0007-*.md docs/history/
```

옮기면서 `status: resolved`로 바꾸고 `## 해결`과 `## 배운 것`을 채운다.
**`id`는 바꾸지 않는다.** 양쪽 README 표도 갱신한다.

`git mv`를 쓴다. 지우고 새로 만들면 파일 이력이 끊긴다.

## 상위

[../README.md](../README.md)
