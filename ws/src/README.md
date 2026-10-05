---
id: index-packages
title: ROS 패키지
type: index
status: active
updated: 2026-10-05
tags: [index, ros2, package]
related: [index-root, doc-rules, doc-architecture, pkg-sim, pkg-manipulation, pkg-perception, pkg-task]
---

# ws/src/

ROS2 패키지. **패키지 하나가 기능 모듈 하나**다.

이 폴더의 내용은 `.gitignore`로 제외되어 있지 않다. 다만 Hiwonder 공식 소스나
참고 저장소는 여기에 클론해서 쓰되 **커밋하지 않는다.**

## 패키지

| id | 패키지 | 책임 | 의존 | 상태 |
| --- | --- | --- | --- | --- |
| `pkg-interfaces` | `rospider_interfaces` | msg / srv / action 정의만 | 없음 | 예정 |
| — | `rospider_description` | URDF, xacro, 메시 — **공식 저장소 것을 링크**(`../hiwonder_rospider/...`, 커밋 안 함) | 없음 | 공식 |
| [`pkg-sim`](rospider_sim/README.md) | `rospider_sim` | 시뮬 전용: URDF 래퍼·월드·launch·브리지, 보행 노드, `imu_lowpass_node`, 시뮬 참값(`sim_truth`), 시뮬 도구 | description | 사용 중 |
| — | `robot_moveit_config` | 공식 MoveIt 설정 (링크, 안 씀) | description | 공식 |
| [`pkg-perception`](rospider_perception/README.md) | `rospider_perception` | 블록·빨간 네모 찾기 (팔 카메라 컬러 영상) | sim(참값 비교만) | 사용 중 |
| [`pkg-manipulation`](rospider_manipulation/README.md) | `rospider_manipulation` | 팔 IK, 집기·놓기·밀기 (`arm_pick_node`) | — | 사용 중 |
| `pkg-navigation` | `rospider_navigation` | Nav2 설정, 이동 스킬 — 지금은 `rospider_sim` config·launch에 있다 | interfaces | 예정 |
| [`pkg-task`](rospider_task/README.md) | `rospider_task` | 작업 순서: 젠가 3층, 찾아 집기, 흩뿌린 젠가 | perception, manipulation, sim | 사용 중 |
| `pkg-bringup` | `rospider_bringup` | 전체 기동 launch, 파라미터 | 전부 | 예정 |

플랫폼은 **ROS 2 Humble (Ubuntu 22.04) + Gazebo Fortress** 로 정했다 — 실기체(Jetson)와 같은 배포판이다
([docker/README.md](../../docker/README.md)).

### 규칙과 다른 곳 (남은 일)

- `rospider_task`가 `rospider_perception`·`rospider_manipulation`을 **라이브러리로 직접 부른다** (아래 "의존 방향"은
  토픽·서비스만 허용). `rospider_interfaces`에 `FindBlocks`·`PickBlock`·`PlaceBlock` 서비스(또는 액션)를 정의해 바꾼다
- 파라미터 일부가 코드 상수다 (`scatter_task`의 서보·정렬 값 등) — `config/*.yaml`로 뺀다
- 보행(`gait_node`)과 Nav2 설정이 `rospider_sim`에 있다 — 실기체에서도 쓸 것이라 `rospider_navigation`(또는 locomotion)으로 옮긴다

## 의존 방향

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
통신한다. 공유 메시지 타입은 `rospider_interfaces`에 정의한다.

## 패키지 내부 구조

```
rospider_manipulation/
├── package.xml
├── setup.py                  (Python) 또는 CMakeLists.txt (C++)
├── README.md                 ← 필수
├── config/
│   └── manipulation.yaml
├── launch/
│   └── manipulation.launch.py
├── rospider_manipulation/
│   └── *.py
└── test/
```

## 작성 규약

- 패키지명은 `rospider_<모듈>`. 소문자 + 언더스코어
- **패키지마다 `README.md`를 둔다.** 아래 항목이 필수다
  - front matter (`id: pkg-<모듈>`, `type: package`)
  - 이 패키지가 무엇을 하는가 (3~5줄)
  - **구독하는 토픽 / 발행하는 토픽 / 제공하는 서비스** 표
  - 주요 파라미터와 기본값
  - 실행 방법 한 줄
- 새 패키지를 만들면 **위 표에 행을 추가하고 상태를 갱신한다**
- 파라미터는 전부 `config/*.yaml`. 코드에 하드코딩 금지
- 시뮬/실기체 분기는 코드의 `if sim:`이 아니라 launch 인자와 별도 yaml로
- 노드는 명사, 서비스는 동사로 이름 짓는다

토픽·프레임 명명 규칙은 [../../규칙.md](../../규칙.md) 5절.

## 패키지 README 템플릿

```markdown
---
id: pkg-manipulation
title: rospider_manipulation
type: package
status: active
updated: YYYY-MM-DD
tags: [arm, grasp, ik]
related: [doc-architecture, pkg-interfaces]
---

# rospider_manipulation

팔의 역기구학, 파지, 배치를 담당한다. 배치 직전 재검출 루프를 포함한다.

## 인터페이스

| 방향 | 이름 | 타입 |
| --- | --- | --- |
| 구독 | `/perception/blocks` | `rospider_interfaces/BlockArray` |
| 서비스 | `/manipulation/pick_block` | `rospider_interfaces/PickBlock` |
| 서비스 | `/manipulation/place_block` | `rospider_interfaces/PlaceBlock` |

## 파라미터

| 이름 | 기본값 | 설명 |
| --- | --- | --- |
| `grasp.approach_height` | 0.08 | m, 블록 위 접근 높이 |

## 실행

```bash
ros2 launch rospider_manipulation manipulation.launch.py sim:=true
```
```

## 상위

[../../README.md](../../README.md) · [../../AGENTS.md](../../AGENTS.md)
