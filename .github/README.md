---
id: index-github
title: .github/ — CI와 검사 스크립트
type: index
status: active
updated: 2026-10-23
tags: [ci, scripts]
related: [index-root, doc-rules]
---

# .github/ — CI와 검사 스크립트

| 파일 | 무엇 |
| --- | --- |
| `workflows/checks.yml` | PR·push 때 아래 검사 셋을 돌린다 |
| `scripts/check_graph.py` | 문서 front matter·`related` 그래프 (고아·깨진 id) |
| `scripts/check_links.py` | 마크다운 링크가 git이 추적하는 파일을 가리키는지 |
| `scripts/check_style.py` | Python 탭·80자·타입 힌트·docstring (규칙.md 3부) |
| `ISSUE_TEMPLATE/` `pull_request_template.md` | 이슈·PR 양식 |

커밋 전에 `python3 .github/scripts/check_graph.py && python3 .github/scripts/check_links.py && python3 .github/scripts/check_style.py`.
