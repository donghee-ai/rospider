---
id: issue-0001
title: Fortress에서 gz_ros2_control을 붙이면 시뮬이 멈춘다
type: postmortem
status: resolved
updated: 2026-10-06
tags: [simulation, gazebo, fortress, ros2-control, humble]
related: [index-blocked, exp-0001, guide-simulation-ko, doc-urdf-changes]
---

# ISSUE-0001. Fortress에서 gz_ros2_control을 붙이면 시뮬이 멈춘다

- 상태: **해결** (2026-09-23)
- 발견: 2026-09-22
- 영역: simulation

## 증상

Ubuntu 22.04 + ROS 2 Humble + Gazebo Fortress에서 로봇을 스폰하면 **서버가 CPU 100%를
쓰면서 시뮬 시간이 한 발도 나가지 않는다.** `/clock`도 `/joint_states`도 데이터가 없다.
오류 메시지는 없다. 로그는 "Loading controller_manager"까지 정상으로 찍힌다.

## 어디까지 확인했나

| 확인 | 결과 |
| --- | --- |
| 월드만 띄우기 (로봇 없음) | **정상** — 클럭 진행 |
| URDF를 파일에서 직접 스폰 (robot_state_publisher 없음) | **정상** — 이때 플러그인은 robot_description을 못 구해 건너뛴다 |
| 런치로 스폰 (robot_state_publisher 있음) | **멈춤** — 플러그인이 붙는 순간 |
| 컨트롤러 스포너를 끄고 실행 | **멈춤** — 스포너와 무관 |
| `update_rate` 200 → 1000 (물리 1000Hz와 일치) | **부분 해결** — 클럭이 돌지만 0.3 Hz (실시간의 0.03%) |
| 물리 250Hz + `update_rate` 250 | **다시 멈춤** |

즉 `update_rate`와 물리 주기의 조합에 따라 교착이 생겼다 없어졌다 한다.

## 같이 고친 것 (이건 해결됨)

이식 과정에서 나온 다른 문제 셋은 원인을 찾아 고쳤다.

| 증상 | 원인 | 해결 |
| --- | --- | --- |
| 월드만 띄워도 시뮬이 안 나간다 | `<physics type="ignored">`는 Harmonic 값이다. Fortress는 못 읽어 물리가 안 붙는다 | `type="ode"` |
| 센서가 붙으면 서버가 죽거나 멈춘다 | Fortress 센서 렌더링은 X 디스플레이가 필요하다. SSH 세션은 `DISPLAY`가 비어 있다 | compose에 `DISPLAY=${DISPLAY:-:0}` |
| EGL dri2 생성 실패 후 정지 | `<render_engine>ogre2</render_engine>`. Fortress 기본 월드도 `ogre`를 쓴다 | `ogre`로 교체 |

## 원인 — 교착이 아니라 물리 계산이었다

추측을 멈추고 **멈춘 서버에 gdb를 붙여 스택을 떴다.** 100개 스레드 중 실제로 도는 것은 둘이었고,
그중 하나가 이것이었다.

```
#0  dart::external::ode::_dDot ...          libdart-external-odelcpsolver
#2  dart::external::ode::dSolveLCP ...
#3  dart::constraint::BoxedLcpConstraintSolver::solveConstrainedGroup
#5  dart::simulation::World::step
```

**교착이 아니었다. 물리 솔버가 갈리고 있었다.**

공식 URDF는 충돌 형상에 시각 메시를 그대로 쓴다 — 충돌 요소 47개 중 41개가 메시,
삼각형 합계 158만 개. 여섯 다리가 바닥에 닿는 순간 접촉 후보가 폭발해
한 스텝이 수 초씩 걸렸다. 밖에서 보면 "멈춘 것"과 구별되지 않는다.

`update_rate`를 바꿀 때마다 결과가 달라 보였던 것도 이것 때문이다 —
컨트롤러 주기가 빠를수록 접촉이 더 자주 계산돼 더 느려졌을 뿐, 원인과는 무관했다.

## 해결

`tools/make_sim_urdf.py`가 xacro를 펼치면서 충돌 형상을 바꾼다.

| | 전 | 후 |
| --- | --- | --- |
| 충돌 요소 | 47개 (메시 41) | **7개 (발끝 구)** |
| 실시간 계수 | 0.003 | **0.99** |
| 전진 속도 | 측정 불가 | 62 mm/s (공시 30~50) |

바닥에 닿는 곳은 발끝뿐이라 나머지 충돌은 지웠다. 되돌리려면 `--keep-all`.

**감수하는 것**: 자기충돌과 몸통 접촉을 못 본다. 험지 보행이나 넘어짐을 다룰 때는
발끝 말고도 형상이 필요하다. 그때는 단순 도형(캡슐·박스)을 손으로 넣는다.

## 교훈

- "멈췄다"와 "느리다"는 밖에서 구별되지 않는다. **CPU를 쓰고 있으면 멈춘 게 아니다**
- 파라미터를 바꿔 가며 찍지 말고 스택을 떴어야 했다. gdb 한 번이 실험 여섯 번보다 빨랐다
