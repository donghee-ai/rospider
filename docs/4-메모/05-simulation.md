---
id: doc-simulation
title: 시뮬레이션
type: design
status: draft
updated: 2026-10-07
tags: [gazebo, mujoco, isaac, urdf]
related: [doc-hardware, adr-0002, guide-setup-ko, pkg-sim]
---

# 05. 시뮬레이션

## URDF 확보

**URDF는 공식 제공된다.** Hiwonder 제품 설명에 정확한 URDF 모델 제공과 Gazebo
연동이 명시돼 있고, 공식 저장소에 `simulations/` 패키지가 포함돼 있다.

```bash
git clone https://github.com/Hiwonder/ROSpider.git ~/rospider/ws
cd ~/rospider/ws
git branch -a                 # Orin 계열 브랜치 확인
ls src/simulations/           # URDF/xacro, 메시, launch 확인
find . -name "*.urdf*" -o -name "*.xacro" | head -50
find . -name "*.stl" -o -name "*.dae" | head -20
```

없거나 불완전하면 공급처에 요청한다. 함께 받아야 할 것:

- URDF/xacro 본체
- 메시 파일 (STL / OBJ / DAE)
- 충돌용 단순화 메시
- 관성값 (mass, inertia)
- 관절 한계·토크 한계
- 액추에이터 스펙 (서보 모델, 감속비, 최대 토크)
- 팔 마운트 위치·자세

## 엔진 선택

| 엔진 | 공식 지원 | 판단 |
| --- | --- | --- |
| **Gazebo** | 있음 (URDF + launch 제공) | **여기서 시작** |
| **MuJoCo** | 없음, URDF→MJCF 변환 필요 | 파지 접촉 실험용으로 2순위 |
| **Isaac Sim** | 없음, URDF Importer로 변환 | RL 필요 시 3순위 |

실기체가 10월 2주차에 오고 그 전까지 시뮬 중심이면 **Gazebo가 압도적으로 빠르다.**
공식 URDF와 컨트롤러 설정이 그대로 맞고, 실기체 전환 시 같은 ROS2 토픽을 쓰므로
코드 재사용률이 높다.

판단 기준:

- 데모 파이프라인을 검증하고 싶다 → **Gazebo**
- 젠가 파지·적층의 접촉 동역학을 정밀하게 보고 싶다 → **MuJoCo**
- 보행이나 파지 정책을 강화학습으로 뽑고 싶다 → **Isaac Sim**

## 1단계 — Gazebo

목표 구조는 [luongdev-bot/ros2_ws](https://github.com/luongdev-bot/ros2_ws)가
Hiwonder JetRover로 만든 것과 같다. 3패키지로 재구성한다.

```
src/simulations/
├── rospider_description/   URDF/xacro + 메시 + RViz display
├── rospider_gazebo/        world, bridge config, launch
└── rospider_moveit_config/ SRDF, 컨트롤러, 플래닝 (Setup Assistant 생성)
```

### 알려진 함정

위 저장소가 정리해 둔 문제들. 우리도 똑같이 겪는다.

| 증상 | 원인 | 고칠 곳 |
| --- | --- | --- |
| 팔이 중력에 처짐 | `gz_ros2_control`에 `position_proportional_gain` 없음 | `*.ros2_control.xacro` |
| 그리퍼 손가락이 흐물거림 | Gazebo Fortress가 `<mimic>` 물리를 지원 안 함 | mimic 관절에 `<dynamics damping friction>` 추가 |
| `move_group` 시작 시 크래시 | `max_velocity`/`max_acceleration`이 정수로 들어감 | `joint_limits.yaml`을 실수로 |
| Octomap이 카메라 데이터를 못 받음 | Gazebo 카메라 TF 프레임명과 URDF 링크명 불일치 | launch에 static TF bridge 추가 |

### 순서

1. URDF 로드 확인 (`robot_state_publisher` + RViz)
2. Gazebo에 스폰, 다리 18관절이 서 있는지 확인
3. **팔만 먼저** MoveIt2로 움직여보기 (다리는 고정)
4. 보행 붙이기
5. 젠가 블록 모델과 테이블 world 구성
6. 인식 → 파지 → 배치 파이프라인 완성

## 2단계 — MuJoCo

URDF를 MJCF로 컴파일해 쓴다.

```bash
python -c "import mujoco; m = mujoco.MjModel.from_xml_path('rospider.urdf')"
# 또는 compile 유틸로 MJCF 저장
```

### 변환 시 할 일

- **`<actuator>`를 직접 작성해야 한다.** URDF에는 액추에이터 정의가 없다.
  버스 서보는 위치 제어이므로 `position` 액추에이터로 모델링
- **메시는 STL/OBJ만** 지원. DAE는 변환하고 `package://` 경로도 수정
- **관성값 검증.** 교육용 키트 URDF는 관성값이 형식적으로만 채워진 경우가 많다.
  질량 합계를 3.2kg 실측치와 대조할 것. 틀리면 발산한다
- **충돌 메시 단순화.** 다리 6개 × 3관절 + 팔 6축이면 충돌 쌍이 많다
- **폐쇄 링키지.** URDF는 트리 구조만 지원한다. 다리에 4절 링키지가 있으면
  `equality` 제약 또는 등가 모델로 처리

### 쓸 데

접촉 안정성이 Gazebo보다 낫다. 젠가를 놓는 순간의 접촉, 블록이 미끄러지는
거동, 탑이 무너지는 조건을 볼 때 쓴다. 다만 **그리퍼 접촉은 두 엔진 모두
근사 모델이라 실물과 차이가 크다. 시뮬 성공률을 그대로 믿지 말 것.**

## 3단계 — Isaac Sim

URDF Importer로 USD 변환이 바로 된다. 관절 드라이브 게인(stiffness/damping)은
거의 항상 재튜닝이 필요하다. 기본값이면 팔이 흐느적거리거나 발진한다.

RTX GPU와 nvidia-container-toolkit이 필요하고 컨테이너 이미지가 별도다
(`nvcr.io/nvidia/isaac-sim`). Gazebo/MuJoCo와 같은 이미지에 넣지 않는다.

강화학습이나 대규모 병렬 학습이 필요해질 때만 착수한다.

## 공통 확인 사항

시뮬에서 **반드시 먼저 측정할 것**: 팔을 최대로 뻗었을 때 몸통이 실제로 얼마나
기우는가. 이 값이 재검출 루프가 필요한지, 초기 캘리브레이션 한 번으로 끝나는지를
가른다. [04-architecture](../4-메모/04-architecture.md)의 정렬 전략이 여기에 달려 있다.
