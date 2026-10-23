---
id: index-blocked
title: 알려진 이슈
type: index
status: active
updated: 2026-10-24
tags: [index, issue, troubleshooting]
related: [index-docs, index-facts, doc-rules, issue-template, issue-0002, issue-0003, issue-0004, issue-0005, index-root, issue-0006, issue-0007, issue-0008, issue-0009]
| [issue-0008](이슈-0008-공식URDF-end_RM-원점.md) | 공식 URDF의 `end_RM` 발끝 기준점이 다른 다리와 15.7 mm 어긋남(CAD 내보내기) — 우리 다리 오도메트리에만 영향 — 한 줄 고친 사본 `urdf/official_fixed/` | 해결 | official | 2026-10-15 |
| [issue-0009](이슈-0009-예전스택-회귀-6of9.md) | 예전 스택 흩뿌린 젠가 회귀 9/9 → 6/9 — 관절 한계 좁힘은 고침, 나머지는 10-23 이전 커밋에서도 재현(걸림) | 열림 | legacy | 2026-10-24 |
---

# docs/5-막힌것/

한 시간 넘게 막혔던 문제와 그 원인·해결. 해결돼도 지우지 않고 `status: resolved`로 둔다.

> **GitHub Issues와 역할이 다르다.** GitHub Issues는 "누가 언제까지 할 일"을
> 다루는 작업 추적이고, 여기는 "왜 안 되고 어떻게 고쳤나"를 남기는 지식 기록이다.

## 목록

| id | 제목 | 상태 | 영역 | 발견 |
| --- | --- | --- | --- | --- |
| [issue-0001](이슈-0001-fortress-멈춤.md) | Fortress에서 gz_ros2_control을 붙이면 시뮬이 멈춘다 | 해결 | simulation | 2026-09-23 |
| [issue-0002](이슈-0002-로봇이-작업대를-통과.md) | 시뮬 로봇이 작업대 안에 파묻힌 채 쌓기를 했다 (충돌 형상 현실성) | 우회 중 | simulation | 2026-09-23 |
| [issue-0003](이슈-0003-손가락-접촉이-시뮬을-느리게.md) | 손가락이 블록에 닿으면 Gazebo가 30배 느려진다 (벽시계 기다림과 겹쳐 쌓기가 틀어짐) | 우회 중 | simulation | 2026-09-24 |
| [issue-0004](이슈-0004-밀린-블록이-돌고-미끄러짐.md) | 밀어 붙인 젠가 블록이 돌고 긴 축으로 미끄러졌다 (손목 고정 + 마찰 피라미드 + 아래층 끝 밖) | 해결 | simulation | 2026-09-25 |
| [issue-0005](이슈-0005-아이작-질량없는-링크.md) | Isaac에서 팔이 처지고 접혔다 — 질량 없는 링크를 PhysX가 1 kg으로 읽음 | 해결 | simulation | 2026-10-07 |
| [issue-0006](이슈-0006-SLAM-지도가-일그러짐.md) | 집 월드에서 SLAM 지도가 일그러진다 (참값 오도메트리로도) — 다리 로봇 2D 라이다 | 해결 (시뮬 TB3 — Cartographer로. AWS는 다시 안 잼) | navigation | 2026-10-07 |
| [issue-0007](이슈-0007-공식컨테이너-AWS월드-묶음멈춤.md) | 공식 컨테이너에서 AWS 월드가 안 떠 밤샘 묶음이 6시간 반 멈춤 + 공식 Nav2가 판 뒤에 남아 다음 판 즉시 실패 | 해결 | simulation | 2026-10-13 |

## 파일을 만드는 기준

하나라도 해당하면 만든다.

- 원인을 찾는 데 한 시간 이상 걸렸다
- 다른 사람이 똑같이 겪을 것 같다
- 해결 못 했고 우회하고 있다
- 하드웨어나 외부 라이브러리 쪽 제약이다

단순 버그, 오타, 기능 요청은 GitHub Issues에서 끝낸다.
**여기에 사소한 것까지 쌓으면 금방 썩는다.**

## 작성 규약

- 파일명은 `이슈-NNNN-짧은제목.md`. 번호는 4자리 순번
- `id`는 `issue-NNNN`. GitHub 이슈 번호와 별개다
- `type: issue`(해결 후 `postmortem`), `status`는 `blocked` · `draft` · `resolved`
- 영역 태그: `simulation` / `hardware` / `perception` / `manipulation` /
  `navigation` / `infra` / `docs`
- **원인이 미확인이면 "미확인"이라고 쓴다.** 추측을 원인처럼 적지 않는다
- 재현 명령을 반드시 넣는다. 없으면 남이 확인할 수 없다
- 새 파일을 만들면 위 목록 표에 행을 추가한다

양식: [양식.md](양식.md)

## 해결되면

파일은 **그 자리에 둔다.** `status: resolved`로 바꾸고 `## 해결`과 `## 배운 것`을 채운다.
**`id`는 바꾸지 않는다.** 위 목록 표의 상태도 `해결`로 고친다.

## 상위

[../README.md](../README.md)
