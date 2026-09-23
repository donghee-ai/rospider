---
id: index-ours
title: 우리가 해 본 것
type: index
status: active
updated: 2026-09-22
tags: [experiment, simulation, record]
related: [index-root, index-follow, index-sources, doc-facts, guide-simulation-ko, exp-0001, exp-0002, exp-template, issue-0001, exp-0003, exp-0004, exp-0005, exp-0006, exp-0007]
---

# 2. 우리가 해 본 것

**공식 튜토리얼에 없는데 우리가 해 본 것.** 공식 재현은 [1-따라하기/](../1-따라하기/)에 있다.
섞지 않는다 — 강의 자료는 공식 재현만 쓰고, 여기 있는 것은 우리 판단의 근거다.

## 파일 규칙

| 항목 | 규칙 |
| --- | --- |
| 파일 이름 | `EXP-0001-짧은-제목.md` |
| `id` | `exp-0001` |
| 번호 | 한 번 매기면 바꾸지 않는다 |
| 양식 | [TEMPLATE.md](TEMPLATE.md) |

## 목록

| # | 무엇 | 결과 | 상태 |
| --- | --- | --- | --- |
| [0001](EXP-0001-sim-bringup.md) | 공식 URDF로 시뮬레이터 3종 브링업 | 세 시뮬 모두 관절 29개 일치, 보행·WASD 동작 | 완료 |
| [0002](EXP-0002-state-estimation.md) | 실기체와 같은 센서 체인으로 상태 추정·SLAM | EKF 오차 +1.5%, 24.6×24.4 m 지도 | 완료 |

자세한 절차는 [2-우리가한것/실행방법/ko/SIMULATION.md](../2-우리가한것/실행방법/ko/SIMULATION.md), 확인된 사실은
[3-사실과출처/14-findings](../3-사실과출처/확인한사실.md)에 있다. 여기에는 **무엇을 왜 해 봤고 무엇을 알았는지**만 적는다.
