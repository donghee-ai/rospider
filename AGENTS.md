---
id: index-agents
title: AI 에이전트 진입점
type: index
status: active
updated: 2026-10-23
tags: [agent, navigation, knowledge-graph]
related: [index-root, doc-rules, index-claude, index-packages, log-changelog, index-official]
---

# AGENTS.md

**이 저장소를 읽는 AI 에이전트는 여기서 시작한다.**

저장소는 지식그래프로 구성되어 있다. 모든 문서는 노드이고 front matter의
`related` 필드가 엣지다. 모든 폴더에는 진입점 `README.md`가 있다.

---

## 폴더 (2026-10 정리)

| 폴더 | 무엇 | 인용해도 되나 |
| --- | --- | --- |
| `docs/1-따라하기/` | 공식 튜토리얼 재현 기록 | 예 |
| `docs/2-우리가한것/` | 우리가 따로 해 본 것 (실험, 실행 방법) | 예 (환경 차이 명시할 것) |
| `docs/3-사실과출처/` | 확정된 사실, 외부 자료 출처 | 예 |
| `docs/4-메모/` | 확정 전 설계·계획 | **아니오** |
| `docs/5-막힌것/` | 한 시간 넘게 막혔던 문제와 해결 | 예 |
| `결정기록/` | 결정 기록 (저장소에 없음, 로컬 보관) | 로컬에서만 |
| `docker/` | 개발 컨테이너 (Humble + Fortress) | 예 |
| `ws/src/` | ROS 2 패키지 13개: 시뮬과 무관한 구조(`_interfaces`·`_locomotion`·`_navigation`·`_perception`·`_manipulation`·`_task`·`_bringup`·`_moveit_config`) + 백엔드(`_gazebo`·`_isaac`, 공통 `_sim_description`·`_sim_client`), 보조 `_sim` ([목록](ws/src/README.md)). 예전 스택 — 주 작업은 `ws_official/` | 예 |
| `ws_official/` | **공식 뼈대 스택** — 공식 패키지 25개를 고치지 않고 시뮬에서 돌린다. 하드웨어 드라이버 셋·aarch64 `.so`만 가상 하드웨어로 ([README](ws_official/README.md)). 공식 사본 `src/hiwonder/`는 커밋 안 함 | 예 |
| `reports/` | 날짜별 보고 원고 (팀장 보고). 숫자의 근거는 `docs/2-우리가한것/`의 실험 기록 | 예 (실험 기록을 함께 가리킬 것) |
| `physical_class/` | 수업 과제 (Isaac RGB+Depth 융합 집기). **git 제외** — 별도 저장소 [rospider-sensor-fusion](https://github.com/donghee-ai/rospider-sensor-fusion) | 아니오 (저장소에 없음) |
| `CHANGELOG.md` | **원장 (하나뿐)** — 무엇이 언제 들어오고 빠졌나 | 예 |

**공식 자료 재현과 우리 실험을 섞지 않는다.** 강의 자료는 `docs/1-따라하기/`만 쓴다.

## 1. 프로젝트 한 문단

Hiwonder ROSpider 헥사포드(18DOF + 6DOF 팔)의 공식 자료를 (1) 전부 따라해 보고
(2) 한국어화하고 (3) 강의 영상으로 만든다.
컨트롤러는 미확정이고, Jetson Orin Nano
Developer Kit 2대를 보유하고 있다. 실기체 도착은 기존에 들은 10월 2주차이며 주문 확정 후
다시 확인한다. **젠가 적층 데모는 검토했던 안이다** ([adr-0004](결정기록/ADR-0004-education-materials-pivot.md)).

**용접은 범위 밖이다.** 초기 논의에 등장하나 [adr-0001](결정기록/ADR-0001-pick-and-place-scope.md)로 폐기됐다.

---

## 2. 탐색 순서

```
AGENTS.md              ← 지금 여기
  └── README.md        전체 인덱스
        ├── docs/1-따라하기/README.md     공식 튜토리얼 재현
        ├── docs/2-우리가한것/README.md   우리 실험 목록
        │     └── 실행방법/README.md      실행 절차 (ko/en)
        ├── docs/3-사실과출처/README.md   확인된 사실·출처
        ├── docs/4-메모/README.md         확정 전 초안
        ├── docs/5-막힌것/README.md       막혔던 문제와 해결
        ├── 결정기록/README.md            왜 그렇게 정했나 (로컬 전용)
        ├── docker/README.md              컨테이너 구성
        ├── ws_official/README.md         공식 뼈대 스택 (주 작업 공간)
        │     └── src/README.md           우리 패키지 5개 목차
        └── ws/src/README.md              예전 스택 ROS 패키지 목차
```

**질문에 답하기 전에 관련 폴더의 README를 먼저 읽는다.**
개별 문서로 바로 들어가면 맥락을 놓친다.

---

## 3. 무엇을 어디서 찾나

| 질문 | 읽을 곳 |
| --- | --- |
| 이 프로젝트가 뭐야 | [docs/3-사실과출처/프로젝트개요.md](docs/3-사실과출처/프로젝트개요.md) |
| 로봇 사양이 어떻게 돼 | [docs/3-사실과출처/하드웨어.md](docs/3-사실과출처/하드웨어.md) |
| 키트는 뭘 사야 해 | [docs/3-사실과출처/키트비교.md](docs/3-사실과출처/키트비교.md) |
| 컨트롤러는 뭘 써야 해 | [docs/3-사실과출처/컨트롤러비교.md](docs/3-사실과출처/컨트롤러비교.md) |
| 튜토리얼 한국어화·강의는 어떻게 해 | [docs/3-사실과출처/교재분석.md](docs/3-사실과출처/교재분석.md) |
| 젠가 태스크(검토했던 안)는 뭐였어 | [docs/4-메모/03-scenario.md](docs/4-메모/03-scenario.md) |
| 제어 구조가 어떻게 돼 | [docs/4-메모/04-architecture.md](docs/4-메모/04-architecture.md) |
| 시뮬레이터 뭘 쓰고 왜 | [docs/4-메모/05-simulation.md](docs/4-메모/05-simulation.md) |
| 일정이 어떻게 돼 | [docs/4-메모/06-roadmap.md](docs/4-메모/06-roadmap.md) |
| 참고 저장소·논문 | [docs/3-사실과출처/출처-README.md](docs/3-사실과출처/출처-README.md) |
| 폴더·패키지 규칙 | [규칙.md](규칙.md) |
| 문서 작성 규칙 | [규칙.md](규칙.md) |
| 왜 X를 안 쓰기로 했어 | [결정기록/](결정기록/) |
| X가 안 되는데 | [docs/5-막힌것/](docs/5-막힌것/), 가이드의 "막힌 곳" 표 ([SIMULATION.md](docs/2-우리가한것/실행방법/ko/SIMULATION.md)) |
| 무엇이 언제 바뀌었어 | [CHANGELOG.md](CHANGELOG.md) (원장은 이것 하나) |
| ROS 패키지가 뭐가 있어 | [ws/src/README.md](ws/src/README.md) |
| 환경을 어떻게 세팅해 | [docs/2-우리가한것/실행방법/ko/SETUP.md](docs/2-우리가한것/실행방법/ko/SETUP.md) |
| 브랜치·PR·커밋 규칙 | [CONTRIBUTING.md](CONTRIBUTING.md) (RobosEasy 컨벤션: `main`/`develop`/`feature`, `Tag: 설명`) |
| Python 코드 규칙 | [규칙.md](규칙.md) 3부 (탭, 80자, 타입 힌트, `is_`/`has_`) |

---

## 4. 확정된 사실 (추측하지 말 것)

에이전트가 자주 틀리는 지점이다. 아래는 **확인된 사실**이다.

| 사실 | 근거 |
| --- | --- |
| 젠가 적층은 확정 목표가 아니다. 검토했던 안 | [adr-0004](결정기록/ADR-0004-education-materials-pivot.md) |
| 용접은 범위 밖 | [adr-0001](결정기록/ADR-0001-pick-and-place-scope.md) |
| "Jetson Nano 8GB"는 존재하지 않음 | [doc-hardware](docs/3-사실과출처/하드웨어.md) |
| 판매 구성은 키트 4종 × 컨트롤러 6종. 가격은 키트 기본가 + 컨트롤러 추가금 | [doc-kit-comparison](docs/3-사실과출처/키트비교.md) |
| 포장 목록 이미지상 키트 간 차이는 카메라(단안/뎁스)와 음성 모듈(없음/WonderEcho Pro/6마이크). 팔·LiDAR 공통 여부는 미확인 | [doc-kit-comparison](docs/3-사실과출처/키트비교.md) |
| Orin Nano Dev Kit은 소프트웨어 업데이트로 Super가 된다. 67 TOPS·102GB/s는 8GB 모듈 수치 | [doc-controller-comparison](docs/3-사실과출처/컨트롤러비교.md) |
| Hiwonder는 시스템 이미지를 저장장치에 넣어 출하한다. Orin 계열은 128GB SSD | [doc-controller-comparison](docs/3-사실과출처/컨트롤러비교.md) |
| 공식 위키는 11장 73절, 컨트롤러별 3판. 목차는 사실상 같다 | [doc-localization-plan](docs/3-사실과출처/교재분석.md) |
| 공개 GitHub 저장소 브랜치는 `Jetson_Nano_ROS2` 하나 | [doc-controller-comparison](docs/3-사실과출처/컨트롤러비교.md) |
| 버스 서보는 위치 제어만. 전류·토크 피드백 없음 | [doc-hardware](docs/3-사실과출처/하드웨어.md) |
| 공식 팔 IK는 소스 비공개. 저장소에는 컴파일된 `.so`만 있음 | [doc-controller-comparison](docs/3-사실과출처/컨트롤러비교.md) |
| 공식 저장소에 URDF가 있다 (팔 5축 + 그리퍼). 패키지 25개의 이름·경로를 실물로 확인 | [ref-repositories](docs/3-사실과출처/출처-repositories.md) |
| 공식 다리 보행 IK(`kinematics.so`)는 aarch64 전용이지만 qemu로 x86에서도 호출된다 (초당 18,600회) | [guide-simulation-ko](docs/2-우리가한것/실행방법/ko/SIMULATION.md) |
| 시뮬에서 걷는다. 평지 직진·회전 확인 (속도는 실험-0016, 기본 명령은 `config/walk.yaml`) | [guide-simulation-ko](docs/2-우리가한것/실행방법/ko/SIMULATION.md) |
| 개발 플랫폼은 **ROS 2 Humble (Ubuntu 22.04) + Gazebo Fortress**, 컨테이너 `rospider-dev:humble`. 실기체·공식 위키와 같은 배포판 | [docker/README.md](docker/README.md), [실험-0003](docs/2-우리가한것/실험-0003-22.04이식.md) |

**미확인 사항을 확정처럼 답하지 않는다.**
현재 미확인: 구매할 Kit 등급·대수, 컨트롤러(Orin Nano Super 8GB)가 번들인지 보유 Dev Kit인지, 팔 페이로드·리치 실측값,
보유 Orin Nano 2대의 모듈 용량·펌웨어, Hiwonder 시스템 이미지 별도 제공 여부,
원문 번역·영상화 허락, 고객사 결과물 형식·납기.

---

## 5. 문서를 수정할 때

1. **front matter의 `updated`를 갱신한다**
2. 새 문서를 만들면 **해당 폴더 README의 목록 표에 행을 추가한다**
3. `related`는 **한 방향**만 적는다 — 새 문서·고친 문서에서 근거가 된 문서 쪽으로. 상대 문서는 고치지 않는다
   - 숫자·경로 같은 사실은 한 곳에만 둔다 (코드·yaml, 또는 문서 하나). 다른 문서는 값을 다시 적지 말고 위치를 가리킨다. 실험 기록(`실험-*`)은 그날 잰 값이라 예외
   - 여러 노드가 쓰는 값은 공용 설정 한 곳에서 읽는다. 노드마다 상수로 다시 적지 않는다 (공식 토픽 이름은 `ws_official/src/rospider_virtual_hw/rospider_virtual_hw/topics.py`, 시뮬 토픽은 `ws/src/rospider_sim_client/rospider_sim_client/contract.py`, 팔 자세는 `servo_map.py`)
4. **`id`는 절대 바꾸지 않는다.** 파일을 옮겨도 유지
5. 기능이 추가·제거되면 [CHANGELOG.md](CHANGELOG.md)의 `[Unreleased]`에 한 줄
6. 설계 판단이면 `결정기록/`에 ADR
7. 한 시간 이상 걸린 문제면 `docs/5-막힌것/`에 기록

상세 규칙은 [규칙.md](규칙.md).

---

## 6. 코드를 수정할 때

ROS 패키지 구조와 의존 규칙은 [규칙.md](규칙.md) 5절.
요약하면:

- 패키지는 `ws/src/rospider_<모듈>/`. 지금 있는 것과 규칙과 다른 곳은 [ws/src/README.md](ws/src/README.md)
- `perception` / `manipulation` / `navigation`은 **서로 직접 import 금지**.
  토픽·서비스로만 통신
- 공유 메시지는 `rospider_interfaces`에 정의
- **좌표, 높이, 임계값을 코드에 하드코딩하지 않는다.** `config/*.yaml`로 뺀다
- 시뮬/실기체 분기는 코드의 `if sim:`이 아니라 launch 인자와 별도 yaml로

---

## 7. 하지 말 것

- 용접 관련 설계를 다시 제안하는 것. 폐기된 방향이다
- 젠가 데모를 현재 목표처럼 다루는 것. 검토했던 안이다 (adr-0004)
- 확인되지 않은 파일 경로나 패키지 이름을 사실처럼 쓰는 것.
  공식 저장소 것은 [ref-repositories](docs/3-사실과출처/출처-repositories.md)의 표만 확인된 것이다
- 외부 저장소(Hiwonder 공식 소스 등)를 이 저장소에 커밋하는 것
- `결정기록/`의 ADR을 삭제하는 것. 뒤집힌 결정도 `status`만 바꿔 남긴다
- `docs/2-우리가한것/실행방법/ko`와 `docs/2-우리가한것/실행방법/en` 중 한쪽만 고치는 것
