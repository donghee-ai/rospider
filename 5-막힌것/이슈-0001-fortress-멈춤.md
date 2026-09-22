---
id: issue-0001
title: Fortress에서 gz_ros2_control을 붙이면 시뮬이 멈춘다
type: issue
status: blocked
updated: 2026-09-23
tags: [simulation, gazebo, fortress, ros2-control, humble]
related: [index-blocked, exp-0001, guide-simulation-ko]
---

# ISSUE-0001. Fortress에서 gz_ros2_control을 붙이면 시뮬이 멈춘다

- 상태: 우회 중 (Gazebo 이식 보류)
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

## 왜 막혔나

Jazzy(Harmonic) 조합에서는 같은 구성이 실시간 계수 0.62로 정상 동작했다.
Humble(Fortress)의 `gz_ros2_control` 0.7.x에서만 나타난다.

## 다음에 해 볼 것

1. `gazebo_ros2_control` + Gazebo Classic 11 조합 — 공식 VM이 이 조합일 가능성이 있다
2. 공식 `robot_gazebo` 패키지 입수 (VM의 `simulations.zip`) — 우리 래퍼가 필요 없어질 수 있다
3. `gz_ros2_control` 소스 빌드 후 업데이트 루프에 로그를 넣어 어디서 도는지 확인

## 영향

- Gazebo 기반 작업(센서·상태 추정·SLAM)은 **당분간 Jazzy 환경(EXP-0001·0002)의 결과를 근거로 쓴다**
- MuJoCo·Isaac·보행 노드는 Gazebo와 무관해 영향 없다
