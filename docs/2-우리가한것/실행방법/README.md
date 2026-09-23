---
id: index-howto
title: 환경 구축 가이드
type: index
status: active
updated: 2026-09-23
tags: [index, guide, setup]
related: [index-root, guide-setup-ko, guide-setup-en, guide-simulation-ko, guide-simulation-en, guide-remote-ko, guide-remote-en, doc-simulation, index-howto-ko, index-howto-en, guide-commands-ko, guide-commands-en]
---

# docs/2-우리가한것/실행방법/

재현 가이드. **한국어와 영문 두 트랙으로 유지한다.**

## 문서

| id | 문서 | 언어 | 상태 |
| --- | --- | --- | --- |
| `guide-commands-ko` | [ko/COMMANDS.md](ko/COMMANDS.md) | 한국어 | active — **여기부터** |
| `guide-commands-en` | [en/COMMANDS.md](en/COMMANDS.md) | English | active |
| `guide-setup-ko` | [ko/SETUP.md](ko/SETUP.md) | 한국어 | active |
| `guide-setup-en` | [en/SETUP.md](en/SETUP.md) | English | active |
| `guide-simulation-ko` | [ko/SIMULATION.md](ko/SIMULATION.md) | 한국어 | draft |
| `guide-simulation-en` | [en/SIMULATION.md](en/SIMULATION.md) | English | draft |
| `guide-remote-ko` | [ko/REMOTE.md](ko/REMOTE.md) | 한국어 | active |
| `guide-remote-en` | [en/REMOTE.md](en/REMOTE.md) | English | active |

## 작성 규약

- **ko와 en은 내용이 같아야 한다.** 절 번호와 구조까지 대응시킨다
- 한쪽만 고치면 CI가 경고한다. PR 본문에 동기화 필요를 명시할 것
- 영어가 부담되면 한국어를 먼저 고치고 PR에 적는다. 다른 사람이 이어받는다
- `id`는 `guide-<이름>-<언어코드>`
- 명령어는 복사해서 바로 붙일 수 있게 쓴다. 설명은 명령 뒤에
- **로봇 없이 따라 할 수 있는 범위와 실기체가 필요한 범위를 구분해 표시한다**
- 막히는 지점은 본문에 녹이지 말고 맨 아래 "문제 해결" 절에 모은다

새 언어를 추가하면 `docs/2-우리가한것/실행방법/<언어코드>/`를 만들고 위 표에 행을 추가한다.

## 상위

[../README.md](../README.md)
