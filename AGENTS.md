---
id: index-agents
title: AI 에이전트 진입점
type: index
status: active
updated: 2026-09-18
tags: [agent, navigation, knowledge-graph]
related: [index-root, doc-schema, doc-conventions, index-claude]
---

# AGENTS.md

**이 저장소를 읽는 AI 에이전트는 여기서 시작한다.**

저장소는 지식그래프로 구성되어 있다. 모든 문서는 노드이고 front matter의
`related` 필드가 엣지다. 모든 폴더에는 진입점 `README.md`가 있다.

---

## 1. 프로젝트 한 문단

Hiwonder ROSpider 헥사포드(18DOF) 위의 6축 팔로, 랜덤 배치된 젠가 블록을
집어 3개씩 3층으로 쌓는 자율 파이프라인. 로보시지 협력 캡스톤이고
포스코이엔씨 경영진 대상 개념 실증 데모가 목표다. 컨트롤러는 Jetson Orin Nano
Super 8GB. 실기체는 2026년 10월 2주차 도착. 그전까지는 시뮬레이션 중심.

**용접은 범위 밖이다.** 초기 논의에 등장하나 [adr-0001](docs/decisions/ADR-0001-pick-and-place-scope.md)로 폐기됐다.

---

## 2. 탐색 순서

```
AGENTS.md              ← 지금 여기
  └── README.md        전체 인덱스
        ├── docs/README.md          설계 문서 목차
        │     ├── 01~09-*.md
        │     ├── decisions/README.md   왜 그렇게 정했나
        │     ├── issues/README.md      지금 안 되는 것
        │     └── history/README.md     해결된 것
        ├── guide/README.md         환경 구축 (ko/en)
        ├── docker/README.md        컨테이너 구성
        └── ws/src/README.md        ROS 패키지 목차
```

**질문에 답하기 전에 관련 폴더의 README를 먼저 읽는다.**
개별 문서로 바로 들어가면 맥락을 놓친다.

---

## 3. 무엇을 어디서 찾나

| 질문 | 읽을 곳 |
| --- | --- |
| 이 프로젝트가 뭐야 | [docs/01-overview.md](docs/01-overview.md) |
| 로봇 사양이 어떻게 돼 | [docs/02-hardware.md](docs/02-hardware.md) |
| 젠가 태스크가 왜 어려워 | [docs/03-scenario.md](docs/03-scenario.md) |
| 제어 구조가 어떻게 돼 | [docs/04-architecture.md](docs/04-architecture.md) |
| 시뮬레이터 뭘 쓰고 왜 | [docs/05-simulation.md](docs/05-simulation.md) |
| 일정이 어떻게 돼 | [docs/06-roadmap.md](docs/06-roadmap.md) |
| 참고 저장소·논문 | [docs/07-references.md](docs/07-references.md) |
| 폴더·패키지 규칙 | [docs/08-conventions.md](docs/08-conventions.md) |
| 문서 작성 규칙 | [docs/09-doc-schema.md](docs/09-doc-schema.md) |
| 왜 X를 안 쓰기로 했어 | [docs/decisions/](docs/decisions/) |
| X가 안 되는데 | [docs/issues/](docs/issues/), [docs/history/](docs/history/) |
| 무엇이 언제 바뀌었어 | [CHANGELOG.md](CHANGELOG.md) |
| 환경을 어떻게 세팅해 | [guide/ko/SETUP.md](guide/ko/SETUP.md) |
| 브랜치·PR 규칙 | [CONTRIBUTING.md](CONTRIBUTING.md) |

---

## 4. 확정된 사실 (추측하지 말 것)

에이전트가 자주 틀리는 지점이다. 아래는 **확인된 사실**이다.

| 사실 | 근거 |
| --- | --- |
| 태스크는 픽앤플레이스. 용접 아님 | [adr-0001](docs/decisions/ADR-0001-pick-and-place-scope.md) |
| 컨트롤러는 Orin Nano Super 8GB. "Jetson Nano 8GB"는 존재하지 않음 | [doc-hardware](docs/02-hardware.md) |
| 버스 서보는 위치 제어만. 전류·토크 피드백 없음 | [doc-hardware](docs/02-hardware.md) |
| 공식 팔 IK 라이브러리는 비공개. 직접 구현해야 함 | [doc-hardware](docs/02-hardware.md) |
| 헥사포드는 정지 상태에서만 팔을 씀 | [doc-overview](docs/01-overview.md) |
| 1순위 시뮬레이터는 Gazebo | [adr-0002](docs/decisions/ADR-0002-gazebo-first.md) |
| VeriGraph 기반 플래닝은 보류 | [adr-0003](docs/decisions/ADR-0003-defer-verigraph.md) |
| 성공 기준은 로보시지가 주지 않음. 팀이 제안 | [doc-scenario](docs/03-scenario.md) |

**미확인 사항을 확정처럼 답하지 않는다.**
현재 미확인: URDF 파일 실물 유무, Kit 등급, 팔 페이로드·리치 실측값.

---

## 5. 문서를 수정할 때

1. **front matter의 `updated`를 갱신한다**
2. 새 문서를 만들면 **해당 폴더 README의 목록 표에 행을 추가한다**
3. `related`를 **양방향**으로 채운다. A가 B를 참조하면 B에도 A를 추가
4. **`id`는 절대 바꾸지 않는다.** 파일을 옮겨도 유지
5. 기능이 추가·제거되면 [CHANGELOG.md](CHANGELOG.md)의 `[Unreleased]`에 한 줄
6. 설계 판단이면 `docs/decisions/`에 ADR
7. 한 시간 이상 걸린 문제면 `docs/issues/`에 기록

상세 규칙은 [docs/09-doc-schema.md](docs/09-doc-schema.md).

---

## 6. 코드를 수정할 때

ROS 패키지 구조와 의존 규칙은 [docs/08-conventions.md](docs/08-conventions.md) 5절.
요약하면:

- 패키지는 `ws/src/rospider_<모듈>/`
- `perception` / `manipulation` / `navigation`은 **서로 직접 import 금지**.
  토픽·서비스로만 통신
- 공유 메시지는 `rospider_interfaces`에 정의
- **좌표, 높이, 임계값을 코드에 하드코딩하지 않는다.** `config/*.yaml`로 뺀다
- 시뮬/실기체 분기는 코드의 `if sim:`이 아니라 launch 인자와 별도 yaml로

---

## 7. 하지 말 것

- 용접 관련 설계를 다시 제안하는 것. 폐기된 방향이다
- 확인되지 않은 URDF 파일 경로나 패키지 이름을 사실처럼 쓰는 것.
  실제 저장소를 열어보기 전까지는 전부 추정이다
- 외부 저장소(Hiwonder 공식 소스 등)를 이 저장소에 커밋하는 것
- `docs/decisions/`의 ADR을 삭제하는 것. 뒤집힌 결정도 `status`만 바꿔 남긴다
- `guide/ko`와 `guide/en` 중 한쪽만 고치는 것
