---
id: index-packages
title: ROS 패키지
type: index
status: active
updated: 2026-10-23
tags: [index, ros2, package]
related: [index-root, doc-rules, doc-architecture, pkg-interfaces, pkg-sim-description, pkg-gazebo, pkg-isaac, pkg-sim-client, pkg-locomotion, pkg-navigation, pkg-perception, pkg-manipulation, pkg-task, pkg-bringup, pkg-sim, doc-quickstart]
---

# ws/src/

ROS2 패키지. **패키지 하나가 기능 모듈 하나**다.

`.gitignore`가 `ws/src/*`를 제외하고 아래 우리 패키지만 다시 넣는다. 그래서 Hiwonder 공식 소스나
참고 저장소를 여기에 두면 **커밋되지 않는다.** 새 우리 패키지는 `.gitignore`에 `!ws/src/<패키지>/`를 더한다.

## 패키지

상태 열의 뜻 (2026-10-13, 공식 뼈대 스택으로 기준을 옮긴 뒤): **공용** = `ws_official/` 공식 스택이 월드·시뮬 URDF·Nav 설정·채점 도구로
빌려 쓰는 패키지(공유판에도 들어감). **예전 스택 전용** = 우리가 다시 짠 보행·집기·작업 쪽으로, 비교 기준과 아이디어 창고로만 두고
더 키우지 않는다. 공용 5개를 `ws_official/src/`로 옮기고 `ws/`를 `ws_legacy/`로 바꾸는 재편은 발표 뒤 ADR로 정한다.

| id | 패키지 | 책임 | 의존 | 상태 |
| --- | --- | --- | --- | --- |
| [`pkg-interfaces`](rospider_interfaces/README.md) | `rospider_interfaces` | msg / srv 정의만 (`ModelPoses`, `SetModelPose`, `GraspAssist`) | 없음 | **공용** — 공식 뼈대 스택(ws_official)이 빌려 씀 |
| — | `rospider_description` | URDF, xacro, 메시 — **공식 저장소 것을 링크**(`../hiwonder_rospider/...`, 커밋 안 함) | 없음 | 공식 |
| [`pkg-sim-description`](rospider_sim_description/README.md) | `rospider_sim_description` | 시뮬 URDF (래퍼 xacro + `make_sim_urdf` + `hardware`), ros2_control 설정 — 두 백엔드 공통 | description | **공용** — 공식 뼈대 스택(ws_official)이 빌려 씀 |
| [`pkg-gazebo`](rospider_gazebo/README.md) | `rospider_gazebo` | Gazebo 백엔드: 월드, launch, 브리지, `imu_lowpass_node`, `sim_services_node` | sim_description, interfaces, sim_client | **공용** — 공식 뼈대 스택(ws_official)이 빌려 씀 |
| [`pkg-isaac`](rospider_isaac/README.md) | `rospider_isaac` | Isaac 백엔드: 브리지, USD 변환, topic_based 제어 launch, `isaac_services_node` | sim_description, interfaces, sim_client | 예전 스택 전용 (보류) |
| [`pkg-sim-client`](rospider_sim_client/README.md) | `rospider_sim_client` | 시뮬 계약 이름·클라이언트 (참값·순간이동·파지 보조) — 시뮬레이터를 모른다 | interfaces | **공용** — 공식 뼈대 스택(ws_official)이 빌려 씀 |
| [`pkg-locomotion`](rospider_locomotion/README.md) | `rospider_locomotion` | 보행 (`/cmd_vel` → 다리, 공식 궤적·IK), WASD | 없음 (IK 서버) | ws_official 시뮬용 보행 모드(`gait:=ours`)가 `gait_node`를 씀 — 시뮬 전용으로 유지 |
| [`pkg-navigation`](rospider_navigation/README.md) | `rospider_navigation` | EKF·SLAM·Nav2 설정과 launch, 지도, 점검 도구 | (sim_client: 점검 도구만) | **공용** — 공식 뼈대 스택(ws_official)이 빌려 씀 |
| [`pkg-perception`](rospider_perception/README.md) | `rospider_perception` | 블록·빨간 네모 찾기 (팔 카메라 컬러 영상) | sim_client (참값 비교만) | 예전 스택 전용 (보류) |
| [`pkg-manipulation`](rospider_manipulation/README.md) | `rospider_manipulation` | 팔 IK, 집기·놓기·밀기 (`arm_pick_node`) | interfaces | 예전 스택 전용 (보류) |
| [`pkg-task`](rospider_task/README.md) | `rospider_task` | 작업 순서: 젠가 3층, 찾아 집기, 흩뿌린 젠가 | perception, manipulation, sim_client | 예전 스택 전용 (보류) |
| [`pkg-bringup`](rospider_bringup/README.md) | `rospider_bringup` | 한 줄 기동 `sim.launch.py backend:=gazebo\|isaac`, `contract_check` | 전부 (launch만) | 예전 스택 전용 (보류) |
| [`pkg-sim`](rospider_sim/README.md) | `rospider_sim` | 보조 도구만: MuJoCo(보류), IK 부호 교정 | sim_description | 축소 (MuJoCo 보류) |
| [`pkg-moveit-config`](rospider_moveit_config/README.md) | `rospider_moveit_config` | 팔 MoveIt (공식 설정을 고침: KDL, 팔 제어기만, 가상 관절 없음) | sim_description | 예전 스택 전용 (보류) |
| — | `robot_moveit_config` | 공식 MoveIt 설정 (링크, 버그 있어 안 씀 — 위 패키지) | description | 공식 |

플랫폼은 **ROS 2 Humble (Ubuntu 22.04) + Gazebo Fortress** 로 정했다 — 실기체(Jetson)와 같은 배포판이다
([docker/README.md](../../docker/README.md)).

### 규칙과 다른 곳 (남은 일)

- `rospider_task`가 `rospider_perception`·`rospider_manipulation`을 **라이브러리로 직접 부른다** (아래 "의존 방향"은
  토픽·서비스만 허용). `rospider_interfaces`에 `FindBlocks`·`Pick`·`Place`를 정의해 바꾼다
- 파라미터 일부가 코드 상수다 (`scatter_task`의 서보·정렬 값 등) — `config/*.yaml`로 뺀다
- 시뮬레이터 이름(`ign`, Isaac)을 아는 패키지는 `rospider_gazebo`·`rospider_isaac`뿐이다 (2026-10 정리, ADR-0007)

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
