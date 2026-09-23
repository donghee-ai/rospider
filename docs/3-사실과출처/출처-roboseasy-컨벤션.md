---
id: ref-roboseasy-convention
title: RobosEasy 코드 컨벤션
type: reference
status: active
updated: 2026-09-23
tags: [convention, git, python, ros2, source]
related: [index-facts, doc-contributing, doc-rules]
---

# RobosEasy 코드 컨벤션

이 저장소가 따르는 팀 규약. **원본은 외부 저장소**이고, 여기에는 무엇이 있는지와 어디에 옮겼는지만 적는다.

| 항목 | 값 |
| --- | --- |
| 저장소 | https://github.com/roboseasy-members/roboseasy_code_convention |
| 기준 커밋 | `d6ca7ac` (2026-07-14) |
| 확인한 날 | 2026-09-23 |

## 문서와 이 저장소에서의 위치

| 원본 문서 | 내용 | 옮긴 곳 |
| --- | --- | --- |
| `roboseasy_git_convention.md` | 커밋 태그, 브랜치, 버전, 금지 사항, `.gitignore` | [CONTRIBUTING.md](../../CONTRIBUTING.md), `.gitignore` |
| `roboseasy_python_convention.md` | 네이밍, 타입 힌트, Docstring, 탭 들여쓰기, 80자, ROS2 노드 패턴 | [규칙.md](../../규칙.md) 3부, `.style.yapf`, `.editorconfig` |
| `roboseasy_ros2_humble_convention.md` | 패키지·실행파일·YAML·토픽 이름, 패키지 README | [규칙.md](../../규칙.md) 1부 5절 |
| `roboseasy_bashrc_alias_guide.md` | 환경 변수, 팀 alias | `docker/Dockerfile` (개발 컨테이너 셸) |
| `roboseasy_cpp_convention.md` | C++17 스타일 | 해당 없음 — 이 저장소에 C++ 코드가 없다 |
| `roboseasy_ros2_jazzy_convention.md` | 24.04 + Jazzy 차이 | 해당 없음 — 기준 환경이 22.04 + Humble이다 |

이 저장소에서 따르지 않는 항목과 그 이유는 [규칙.md](../../규칙.md) 3부 "예외"에 있다.
