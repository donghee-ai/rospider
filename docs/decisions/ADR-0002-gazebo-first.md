---
id: adr-0002
title: Gazebo를 1순위 시뮬레이터로
type: decision
status: active
updated: 2026-09-19
tags: [simulation]
related: [doc-simulation, adr-0004]
---

# ADR-0002. Gazebo를 1순위 시뮬레이터로

- 상태: 채택
- 날짜: 2026-09-18

## 맥락

실기체가 10월 2주차에 도착하고 그전까지 약 3주를 시뮬레이션으로 써야 한다.
Isaac Sim, MuJoCo, Gazebo 중 어디에 먼저 올릴지 정해야 했다.

## 결정

Gazebo로 시작한다. MuJoCo와 Isaac Sim은 필요가 생겼을 때 이식한다.

## 근거

- Hiwonder가 URDF와 Gazebo 연동을 공식 제공한다. 공식 저장소에
  `simulations/` 패키지가 포함되어 있다
- MuJoCo와 Isaac Sim은 공식 지원이 없어 변환 작업이 선행된다
- 실기체 전환 시 같은 ROS2 토픽을 쓰므로 코드 재사용률이 가장 높다
- 같은 계열 기체(JetRover)로 Gazebo + MoveIt2를 구성한 커뮤니티 선례가 있어
  함정 목록을 미리 확보했다

## 결과

- 접촉 동역학 정밀도는 포기한다. 젠가 파지·적층의 접촉을 정밀하게 봐야 할
  필요가 생기면 그때 MuJoCo로 이식한다
- 강화학습 트랙은 당분간 닫힌다. Isaac Sim이 필요해지는 시점이 그때다
- 시뮬 파지 성공률을 실물 성능으로 그대로 믿지 않는다.
  그리퍼 접촉은 어느 엔진에서도 근사 모델이다
