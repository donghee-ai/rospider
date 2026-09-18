---
id: index-history
title: 해결된 이슈
type: index
status: active
updated: 2026-09-18
tags: [index, postmortem, troubleshooting]
related: [index-docs, index-issues, doc-conventions]
---

# docs/history/

해결이 끝난 문제와 그 방법. **같은 문제를 두 번 겪지 않기 위한 기록이다.**

새 문제를 만나면 먼저 여기를 검색한다.

```bash
grep -ri "키워드" docs/history/ docs/issues/
```

## 목록

| id | 제목 | 영역 | 해결일 |
| --- | --- | --- | --- |
| — | 아직 없음 | — | — |

## 작성 규약

- [../issues/](../issues/)에서 `git mv`로 옮겨온다. 여기서 새로 만들지 않는다
- 옮기면서 `status: resolved`, `updated`를 갱신한다
- **`id`는 유지한다.** `issue-0007`은 옮겨도 `issue-0007`이다
- `type`을 `issue`에서 `postmortem`으로 바꾼다
- 아래 두 절을 추가한다
  - `## 해결` — 최종 방법과 관련 PR 번호
  - `## 배운 것` — 한두 줄. 다음에 비슷한 걸 만나면 어디를 먼저 볼지
- 위 목록 표에 행을 추가하고, issues 쪽 표에서 행을 뺀다

**해결됐다고 지우지 않는다.** 이 폴더가 팀의 자산이다.

## 상위

[../README.md](../README.md)
