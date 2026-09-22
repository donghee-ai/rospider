---
id: doc-conventions
title: 저장소 규칙
type: design
status: active
updated: 2026-09-22
tags: [convention, ros, structure]
related: [doc-schema, doc-contributing, index-packages]
---

# 08. 저장소 규칙

폴더 구조, 기록 체계, ROS 패키지 명명 규칙.
**새 파일을 어디에 둘지 헷갈리면 이 문서를 본다.**

---

## 1. 전체 구조

```
rospider/
├── README.md              인덱스
├── AGENTS.md              에이전트 진입점
├── CHANGELOG.md           원장 — 기능 추가·제거 전체 기록
│
├── docs/                  확정된 것만 (사실·규칙·조사 결과)
│   ├── decisions/         결정 기록 — 저장소에 올리지 않는다 (로컬 보관)
│   ├── issues/            알려진 이슈 (미해결)
│   └── history/           해결된 이슈
│
├── reproduce/             공식 튜토리얼 재현 — 장·절 단위. 번역·영상의 원본
├── experiments/           공식에 없는데 우리가 해 본 것
├── reference/             외부 자료 출처 (snapshots/는 커밋 안 함)
├── drafts/                확정 전 — 사실로 인용 금지
├── guide/                 실행 절차서 (ko/en 쌍)
│
├── .github/               PR·이슈 템플릿, CI
├── docker/                개발 컨테이너 (22.04 Humble 기본, Isaac 5.1 별도)
└── ws/src/                ROS2 패키지
```

### 무엇을 어디에 두나

| 내용 | 위치 |
| --- | --- |
| 공식 문서를 따라한 기록 | `reproduce/` |
| 우리가 따로 해 본 것 | `experiments/` |
| 확인된 사실 | `docs/14-findings.md` |
| 출처·링크 | `reference/` |
| 아직 정해지지 않은 것 | `drafts/` |
| 실행 절차 (복붙용) | `guide/` |

**공식 재현과 우리 실험을 한 파일에 섞지 않는다.** 강의 자료는 `reproduce/`만 쓴다.


### 어디에 둘까

| 만든 것 | 위치 |
| --- | --- |
| ROS 노드, 알고리즘 | `ws/src/rospider_<모듈>/` |
| 설계·조사 문서 | `docs/` |
| 왜 이 방식을 골랐는지 | `docs/decisions/` |
| 지금 안 되는 것 | `docs/issues/` |
| 해결한 문제와 그 방법 | `docs/history/` |
| 기능이 들어오고 나간 기록 | `CHANGELOG.md` |

---

## 2. 원장 — CHANGELOG.md

**프로젝트 전체에서 무엇이 언제 들어오고 빠졌는지 한 파일로 본다.**
[Keep a Changelog](https://keepachangelog.com/) 형식을 쓴다.

```markdown
## [Unreleased]

### Added
- 젠가 블록 OBB 기반 파지 자세 산출 (#23)

### Removed
- AnyGrasp 연동 — 젠가에는 과하다고 판단, 기하 계산으로 대체 (#31)

## [v0.3-sim-pick] - 2026-10-03

### Added
- 시뮬에서 블록 1개 집어 놓기 파이프라인 (#18)
```

### 규칙

- **PR을 머지할 때 해당 PR 작성자가 `[Unreleased]`에 한 줄 추가한다**
- 태그를 붙일 때 `[Unreleased]`를 그 버전 섹션으로 내린다
- 구분: `Added` / `Changed` / `Removed` / `Fixed` / `Deprecated`
- **뺀 것을 반드시 적는다.** 왜 뺐는지 한 줄. 나중에 같은 걸 또 시도하는 걸 막는다
- PR 번호를 붙인다. 상세는 PR에서 본다

CHANGELOG에는 **결과만** 적는다. 이유가 길면 `docs/decisions/`로 보낸다.

---

## 3. 결정 기록 — docs/decisions/

**이 폴더는 저장소에 올리지 않는다** (`.gitignore`). 로컬에만 둔다.
다른 문서에서 `related`로 참조하는 것은 그대로 두며, 그래프 검사는 `adr-` 참조의
존재 검사를 건너뛴다.

"왜 Gazebo부터 했나", "왜 VeriGraph를 보류했나" 같은 것.
**나중에 누가 뒤집으려 할 때 근거가 된다.**

파일명: `ADR-0003-gazebo-first.md`

```markdown
# ADR-0003. Gazebo를 1순위 시뮬레이터로

- 상태: 채택
- 날짜: 2026-09-20
- 관련: #12

## 맥락
실기체가 10월 2주차에 오고 그 전까지 3주.

## 결정
Gazebo로 시작한다. MuJoCo와 Isaac은 필요가 생기면 이식한다.

## 근거
- 공식 URDF와 launch가 Gazebo 기준으로 제공됨
- 실기체 전환 시 같은 ROS2 토픽을 써서 코드 재사용률이 높음

## 결과
- 접촉 동역학 정밀도는 포기. 필요해지면 MuJoCo 이식
```

상태는 `채택` / `보류` / `폐기` / `대체됨(ADR-00XX)`.
**한 번 쓴 ADR은 지우지 않는다.** 뒤집힌 결정도 기록으로 남긴다.

---

## 4. 이슈 — docs/issues/ 와 docs/history/

> **GitHub Issues와 역할이 다르다.**
> GitHub Issues는 "누가 언제까지 할 일"을 다루는 **작업 추적**이다.
> 여기는 "이게 왜 안 되고 어떻게 고쳤나"를 남기는 **지식 기록**이다.
> 사소한 작업 이슈까지 파일로 만들지 않는다. 그러면 금방 썩는다.

### 파일을 만드는 기준

아래 중 하나라도 해당하면 만든다.

- 원인을 찾는 데 한 시간 이상 걸렸다
- 다른 사람이 똑같이 겪을 것 같다
- 해결 못 했고 우회하고 있다
- 하드웨어나 외부 라이브러리 쪽 제약이다

단순 버그, 오타, 기능 요청은 GitHub Issues에서 끝낸다.

### 파일명

```
docs/issues/ISSUE-0007-gripper-mimic-wobble.md
```

번호는 4자리 순번. GitHub 이슈 번호와 별개다.

### 형식

```markdown
# ISSUE-0007. Gazebo에서 그리퍼 손가락이 흐물거림

- 상태: 미해결 / 우회 중 / 해결
- 발견: 2026-09-26
- 영역: simulation
- 관련: #34, ADR-0003

## 증상
Gazebo Fortress에서 그리퍼를 닫으면 손가락이 물체를 통과하거나 진동한다.

## 원인
Gazebo Fortress가 URDF의 `<mimic>` 태그에 물리를 적용하지 않는다.

## 우회
mimic 관절에 `<dynamics damping="0.1" friction="0.1"/>` 추가.
완전한 해결은 아니고 진동만 줄어든다.

## 재현
```bash
ros2 launch rospider_gazebo sim.launch.py
ros2 topic pub /gripper_controller/... 
```

## 참고
- luongdev-bot/ros2_ws 에 같은 문제 기록 있음
```

### 해결되면 history로 옮긴다

```bash
git mv docs/issues/ISSUE-0007-*.md docs/history/
```

옮기면서 채운다.

- 상태를 `해결`로
- `## 해결` 절에 최종 방법과 관련 PR 번호
- `## 배운 것` 한두 줄

**`git mv`를 쓴다.** 지우고 새로 만들면 파일 이력이 끊긴다.

### 영역 태그

`simulation` / `hardware` / `perception` / `manipulation` / `navigation` /
`infra` / `docs`

---

## 5. ROS 패키지 — 기능별 모듈화

ROS2에서는 **패키지가 모듈 단위**다. 하나의 패키지는 하나의 책임을 가진다.

### 패키지 구성

| 패키지 | 책임 | 의존 |
| --- | --- | --- |
| `rospider_interfaces` | msg / srv / action 정의만 | 없음 |
| `rospider_description` | URDF, xacro, 메시 | 없음 |
| `rospider_gazebo` | world, 시뮬 launch, bridge | description |
| `rospider_moveit_config` | SRDF, 플래닝, 컨트롤러 | description |
| `rospider_perception` | 블록 검출, 파지 자세 산출 | interfaces |
| `rospider_manipulation` | IK, 파지·배치, 재검출 루프 | interfaces, moveit_config |
| `rospider_navigation` | Nav2 설정, 이동 스킬 | interfaces |
| `rospider_task` | 상태기계, 스킬 오케스트레이션 | interfaces |
| `rospider_bringup` | 전체 기동 launch, 파라미터 | 전부 |

### 의존 규칙

```
interfaces  ←─ 모두가 의존, 아무것도 의존하지 않음
     ↑
perception / manipulation / navigation   ← 서로 직접 의존 금지
     ↑
   task     ← 스킬 호출로만 아래를 부름
     ↑
  bringup   ← launch만
```

**`perception`이 `manipulation`을 직접 import 하지 않는다.** 토픽이나 서비스로
통신한다. 안 그러면 순환 의존이 생기고 따로 테스트할 수 없게 된다.

메시지 타입을 공유해야 하면 `rospider_interfaces`에 정의한다.
이 패키지를 따로 두는 이유가 그것이다.

### 패키지 내부 구조

```
rospider_manipulation/
├── package.xml
├── setup.py                  (Python) 또는 CMakeLists.txt (C++)
├── config/
│   └── manipulation.yaml     파라미터
├── launch/
│   └── manipulation.launch.py
├── rospider_manipulation/    Python 소스
│   ├── __init__.py
│   ├── ik_solver.py
│   ├── grasp_executor.py
│   └── place_executor.py
├── test/
└── README.md                 이 패키지가 뭘 하는지 5줄
```

**패키지마다 README.md를 둔다.** 무엇을 하고, 어떤 토픽을 내보내고 받는지.
5~10줄이면 된다.

### 명명 규칙

| 대상 | 규칙 | 예 |
| --- | --- | --- |
| 패키지 | 소문자 + 언더스코어, `rospider_` 접두 | `rospider_perception` |
| 노드 | 소문자 + 언더스코어, 명사 | `block_detector` |
| 토픽 | `/모듈/대상` | `/perception/blocks` |
| 서비스 | 동사 | `/manipulation/pick_block` |
| 액션 | 동사 + 진행형 대상 | `/task/stack_blocks` |
| 파라미터 | 소문자 + 언더스코어 | `grasp_approach_height` |
| TF 프레임 | ROS 관례 준수 | `base_link`, `camera_link`, `tool0` |

### 하드코딩 금지

좌표, 높이, 임계값, 토픽 이름은 **전부 `config/*.yaml`로 뺀다.**
실기체가 오면 이 값들이 전부 바뀐다. 코드에 박혀 있으면 그날 밤을 샌다.

```yaml
# config/manipulation.yaml
grasp:
  approach_height: 0.08      # m, 블록 위 접근 높이
  gripper_open: 0.04         # m
  retreat_height: 0.12       # m
place:
  slot_gap: 0.003            # m, 블록 사이 간격
  redetect_before_place: true
```

---

## 6. 시뮬과 실기체 분리

같은 코드가 양쪽에서 돌아야 한다. 분기는 **launch 인자**로 처리한다.

```bash
ros2 launch rospider_bringup bringup.launch.py sim:=true
ros2 launch rospider_bringup bringup.launch.py sim:=false
```

노드 코드 안에 `if sim:` 을 넣지 않는다. 파라미터 파일과 launch에서 갈라낸다.

```
config/
├── manipulation.yaml         공통
├── manipulation.sim.yaml     시뮬 오버라이드
└── manipulation.real.yaml    실기체 오버라이드
```

---

## 7. 외부 저장소는 커밋하지 않는다

Hiwonder 공식 소스나 참고 저장소는 클론해서 쓰되 우리 저장소에 넣지 않는다.
`.gitignore`로 막혀 있다.

받는 방법은 `guide/ko/SETUP.md`에 적어 두고, 버전이 중요하면
커밋 해시를 문서에 기록한다.

```markdown
Hiwonder/ROSpider @ a1b2c3d (2026-09-20 기준)
```

---

## 8. 체크리스트

새 기능을 추가할 때:

- [ ] 어느 패키지에 속하는지 정했다 (없으면 새로 만든다)
- [ ] 파라미터를 `config/*.yaml`로 뺐다
- [ ] 패키지 README를 갱신했다
- [ ] `CHANGELOG.md`의 `[Unreleased]`에 한 줄 적었다
- [ ] 설계 판단이 있었다면 `docs/decisions/`에 ADR을 남겼다
- [ ] 한 시간 이상 헤맨 문제가 있었다면 `docs/issues/`에 기록했다
