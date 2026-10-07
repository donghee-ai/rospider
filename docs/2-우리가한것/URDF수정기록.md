---
id: doc-urdf-changes
title: URDF 수정 기록 — 공식 URDF 위에 무엇을 왜 바꿨나
type: reference
status: active
updated: 2026-10-07
tags: [urdf, gazebo, isaac-sim, mujoco, simulation, hardware]
related: [index-ours, doc-environment, doc-hardware, doc-facts, pkg-sim, exp-0004, exp-0012, exp-0013, exp-0015, issue-0001, issue-0002, issue-0003, guide-simulation-ko, guide-simulation-en, exp-0017, doc-tf-check, pkg-sim-description]
---

# URDF 수정 기록

**공식 URDF 파일은 고치지 않는다.** 원본은 Hiwonder 공식 저장소 `Hiwonder/ROSpider`
(브랜치 `Jetson_Nano_ROS2`, 커밋 `490080f`, 2026-06-15)의
`src/simulations/rospider_description/urdf/rospider.xacro`다. `ws/src/rospider_description`으로 링크해 쓴다.
아래는 모두 **우리 쪽 파일에서 덧붙이거나 덮어쓴 것**이다. 링크 길이·관절 원점·메시는 원본 그대로다
(팔 IK `arm_ik.py`도 원본 값을 쓴다).

수정은 세 군데서 한다:
1. **래퍼 xacro** `ws/src/rospider_sim_description/urdf/rospider_sim.urdf.xacro` — 원본을 `include`하고 덧붙인다 (`backend:=gazebo|isaac`은 ros2_control 하드웨어 플러그인만 바꾼다)
2. **`make_sim_urdf`** (`rospider_sim_description`) — xacro를 펼친 결과를 고친다
3. **`hardware.apply()`** (`rospider_sim_description`) — 질량·관절 한계 (모든 시뮬 공통)

| 시뮬 | 거치는 것 |
| --- | --- |
| Gazebo | 1 + 2 + 3 |
| Isaac (`isaac_sim.sh usd` → `make_usd.py`) | 1 + 2 + 3 (2026-10-07부터, + Isaac 전용 아래 표) |
| MuJoCo (`make_mjcf.py`) | 3만 (+ MuJoCo 전용 아래 표) |

**주의:** MuJoCo(보류)는 래퍼 xacro와 `make_sim_urdf`를 거치지 않는다. 그래서 아래 "Gazebo" 행의 수정
(카메라 렌즈 링크, 발끝 중복 충돌 제거, 손가락 도형 등)이 없다. Isaac은 Gazebo와 같은 시뮬 URDF를 쓴다 ([실험-0017](실험-0017-아이작백엔드계약.md)).

## 1. 원본에 없어서 덧붙인 것 (Gazebo, 래퍼 xacro)

| 수정 | 위치 | 왜 | 근거 |
| --- | --- | --- | --- |
| 24축 `ros2_control` (다리 18, 팔 5, 그리퍼), 위치 인터페이스만, 시작 자세 | `pos_joint`·`leg_joints` 매크로 | 원본엔 팔 5 + 그리퍼 1축 `mock_components`뿐이라 다리를 못 움직인다. 버스 서보는 위치 제어만 된다 | [확인한사실](../3-사실과출처/확인한사실.md) 3절 |
| 손가락 5개 mimic 관절도 직접 구동 | 그리퍼 손가락 절 | Fortress 플러그인이 mimic을 자동 적용하지 않아 손가락 하나가 끌려다녔다 | [이슈-0003](../5-막힌것/이슈-0003-손가락-접촉이-시뮬을-느리게.md) |
| 손가락 패드 마찰 μ 2.0, kp·kd | 손가락 패드 마찰 절 | 블록이 손가락 사이에서 미끄러졌다. **효과 없음으로 확인** — DART가 kp·kd를 무시하고, 마찰은 블록 쪽 μ 1.2와 작은 값이 이긴다 | [리서치-simtoreal](../3-사실과출처/리서치-simtoreal실무와상수.md) |
| 파지 보조 DetachableJoint (`link5` ↔ `jenga_0..8`) | `graspable` 매크로 | 위치 제어 그리퍼는 쥐는 힘을 명령할 수 없어 시뮬에서 블록이 빠진다. **시뮬 장치** — 실기체엔 없다 | [실험-0004](실험-0004-팔IK와파지.md) |
| 라이다: 450빔·10 Hz·0.05~12 m·σ 2 cm, `frame_id` | 센서 절 | LD19 사양. 최소 0.05 m는 시뮬 라이다가 자기 하우징을 보는 것을 막으려고. σ는 데이터시트 ±45 mm에서 **추정** | xacro 주석 |
| IMU: 250 Hz(→ `imu_lowpass_node`가 50 Hz로 평균), 잡음·편향 | 센서 절 | 50 Hz 순간값이 50 Hz 보행과 위상이 묶여 회전을 141%로 쟀다. 잡음 값은 **추정**(IMU 칩 미확인) | [실험-0011](실험-0011-자율주행개선.md) |
| 깊이 카메라: 640×400, 수평 71°, 15 fps, 깊이 0.3~3 m | 깊이 카메라 절 | Aurora930 위키 사양. 상품 이미지 사양(74×51°, 0.15~3 m, 12 fps)과 다르다 — 실기체 캘리브레이션으로 확정할 일 | [하드웨어](../3-사실과출처/하드웨어.md) |
| **카메라 렌즈 링크 `depth_cam_lens`** (`depth_cam_link` 앞 +7 mm), 센서를 거기에 | 깊이 카메라 절 | 원본 카메라 링크 원점이 **하우징 메시 안**이다(메시 x −14.2~+5.8 mm). 월드 대각선을 볼 때마다 앞판이 화면을 가려 빈 영상(방향의 약 20%) | [실험-0015](실험-0015-흩뿌린젠가.md), 막힌 곳 122 |

## 2. 펼친 URDF를 고친 것 (Gazebo, `make_sim_urdf.py`)

| 수정 | 함수 | 왜 | 효과 |
| --- | --- | --- | --- |
| 충돌 메시 삼각형을 2%로 줄임 (모양은 그대로, 6,000개 이하 작은 메시는 원본) | `simplify_collision` | 원본 충돌 = 시각 메시(41개, 104만 개). 여섯 다리가 닿으면 실시간의 0.03%로 떨어져 멈춘 듯했다. 발끝 구만 남기면 몸이 작업대를 통과했다 | 104만 → 7.2만 개, 실시간 계수 0.9~1.0 ([이슈-0001](../5-막힌것/이슈-0001-fortress-멈춤.md), [이슈-0002](../5-막힌것/이슈-0002-로봇이-작업대를-통과.md)) |
| 발끝 링크 `end_*`의 충돌 제거 | `drop_duplicate_collisions` | `end_*`가 정강이 메시를 같은 자리에 한 번 더 담아, 겹친 충돌이 접촉 계산을 깼다 | 쥐는 순간 몸통이 8.5~16 mm 꺼지던 것이 8번 중 6번 → 4번 중 0번 ([실험-0013](실험-0013-손가락도형과겹친발충돌.md)) |
| 바깥 손가락 충돌을 상자 16 + 원기둥 2로 | `use_finger_shapes` (`config/finger_boxes.yaml`, `tools/finger_boxes.py`) | 손가락 메시 접촉점이 쌍마다 250개까지 생겨 시뮬이 30배 느려졌다 | 접촉점 250 → 4~5, 실시간 계수 0.27 → 1.0, 쥐는 면 오차 0.23 mm 안 ([이슈-0003](../5-막힌것/이슈-0003-손가락-접촉이-시뮬을-느리게.md)) |

## 3. 질량·관절 한계 (세 시뮬 공통, `hardware.py`)

| 수정 | 왜 | 효과 |
| --- | --- | --- |
| `leg_center_*`·`end_*` 질량을 1e-4 kg으로 | 원본이 다리 셋(70.7 g × 6)과 정강이(32.3 g × 6)를 한 번 더 담는다 (0.424 + 0.194 kg) | — |
| 서보 24개 질량을 CAD 속 제자리에, 배터리 214 g, 나머지를 몸통에 | 원본 CAD 링크 질량에 서보가 없다. 총 3.2 kg(상품 사양). **배터리·나머지 위치는 추정** | 1.662 → 3.200 kg ([실험-0012](실험-0012-하드웨어정의.md)) |
| 관절 토크·속도를 서보 사양으로 (다리·어깨 HX-35H 3.43 N·m·5.82 rad/s 등), joint1 ±120° | 원본 다리 토크 상한 1 N·m — Isaac에서 걷다 주저앉았다 | [실험-0012](실험-0012-하드웨어정의.md), [하드웨어](../3-사실과출처/하드웨어.md) 서보 절 |
| 그리퍼 관절 토크 0.59 N·m(서보의 절반), 바깥 손가락 5 N·m | 평행 링크 근사. 없으면 팔이 16 mm 눌렸다. **두 값 모두 추정** | [실험-0013](실험-0013-손가락도형과겹친발충돌.md) |

## 4. 시뮬별 변환에서만 하는 것

| 시뮬 | 수정 | 왜 |
| --- | --- | --- |
| MuJoCo | `file://` 떼기, `fusestatic=false`, 몸통 freejoint, 위치 액추에이터 24개, 감쇠, mimic 등식, IMU·라이다 사이트, 바닥 (`make_mjcf.py`) | MuJoCo가 URDF를 그대로 못 쓴다 (`file://` 경로 못 읽음, 액추에이터 없음) |
| Isaac | `file://` 떼기, 고정 관절 합치지 않기, 링크마다 볼록 껍질 (`make_usd.py`) | 임포터 기본값으로는 링크가 합쳐지고 충돌이 무거워진다 |
| Isaac (실행 중) | 정강이(`tibla_*`, 발끝 포함)·손가락 말고 충돌 끔, 드라이브 게인 덮어쓰기, mimic 제거, 질량 0 링크 5개에 1e-4 kg, reset 전 0.20 m 올리기 (`isaac_bridge.py`) | 볼록 껍질 전 링크면 앞다리가 명령에서 1 rad 밀리고 몸이 125° 돌았다. 시뮬 URDF는 `end_*` 충돌이 없어 `end_*`만 남기면 바닥을 뚫는다. 5.1 임포터가 게인을 무시한다. PhysX가 질량 0을 1 kg으로 읽어 팔 끝에 3 kg이 붙었다 (실험-0017) |

## 남은 것

- MuJoCo(보류)에도 1·2절(렌즈 링크, `end_*` 중복 제거, 손가락 도형)을 적용 — 다시 쓸 때 시뮬 URDF에서 만든다
- 간략화한 정강이 충돌 메시는 발끝이 원본보다 9 mm 짧다 (0.115 대 0.124 m, `make_sim_urdf` 삼각형 줄이기) — Gazebo·Isaac 둘 다. 발끝 높이에 영향, 다음에 고친다
- 추정 값(배터리·나머지 질량 위치, 그리퍼 토크, 라이다·IMU 잡음)은 실기체를 재서 바꾼다
- 이 원본 URDF가 실기체 치수·관절 영점과 맞는지는 확인하지 않았다
