---
id: exp-0001
title: 공식 URDF로 시뮬레이터 3종 브링업
type: reference
status: active
updated: 2026-09-22
tags: [experiment, simulation, mujoco, gazebo, isaac]
related: [index-experiments, doc-findings, guide-simulation-ko, pkg-sim]
---

# EXP-0001 공식 URDF로 시뮬레이터 3종 브링업

| 항목 | 값 |
| --- | --- |
| 날짜 | 2026-09-20 ~ 2026-09-21 |
| 환경 | 도커 Ubuntu 24.04 + ROS 2 Jazzy, RTX 3090 Ti |
| 상태 | 완료 |

## 왜 해 봤나

실기체 도착 전에 공식 자료를 어디까지 준비할 수 있는지 보려고. 공식 위키 10장이
시뮬레이션을 다루지만 모델 보기까지만이라, 실제로 움직일 수 있는지는 직접 해 봐야 했다.

## 무엇을 했나

공식 URDF 하나를 MuJoCo·Gazebo·Isaac Sim에 올리고, 공식 보행 역기구학(`kinematics.so`)을
ARM64 컨테이너(qemu)에서 돌려 TCP로 빌려 썼다. 절차는
[guide/ko/SIMULATION.md](../guide/ko/SIMULATION.md).

## 결과

| | 걷기 | 센서 | 실시간 계수 | 전진 속도 |
| --- | :---: | :---: | ---: | ---: |
| Gazebo Harmonic | O | O | 0.62 | 18.6 mm/s |
| MuJoCo 3.13 | O | X | 1.00 | 175 mm/s |
| Isaac Sim 6.1 | O | X | 0.60 | 180 mm/s |

- 세 시뮬이 **관절 29개**로 일치
- 공식 IK는 에뮬레이션에서도 초당 18,600회 — 필요량의 62배
- WASD 키보드 조종 가능

## 알게 된 것

- 공식 URDF에는 `<gazebo>` 태그·센서·다리 `ros2_control`이 하나도 없다. 래퍼가 필요하다
- 같은 명령에 시뮬마다 전진 속도가 **10배** 차이 난다. 접촉 처리 차이다
- 공식 IK 각도를 URDF에 넣으면 발끝이 25 mm 어긋난다 (부호는 +1/+1/+1이 맞다)

## 막힌 곳

26건을 [guide/ko/SIMULATION.md](../guide/ko/SIMULATION.md) "막힌 곳" 표 1~26번에 기록했다.

## 한계

- **이 결과는 24.04/Jazzy 환경에서 나온 것이다.** 실기체는 22.04/Humble이다
- URDF 질량이 실제와 다르다 (배터리·컨트롤러 링크 없음). 물리 수치를 실제 성능으로 쓰면 안 된다
- 평지 직진·회전만 확인했다. 험지·균형·넘어짐 복구는 안 했다
