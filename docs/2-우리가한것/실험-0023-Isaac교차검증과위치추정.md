---
id: exp-0023
title: Isaac에서 같은 SLAM·Nav2 (시뮬 사이 교차 검증)과 위치 추정 비교
type: reference
status: active
updated: 2026-10-11
tags: [experiment, slam, amcl, nav2, isaac, sim2real]
related: [index-ours, exp-0022, exp-0017, exp-0021, pkg-navigation, pkg-isaac]
---

# 실험-0023 Isaac 교차 검증과 위치 추정

| 항목 | 값 |
| --- | --- |
| 날짜 | 2026-10-11 |
| 환경 | Isaac Sim 6.1 (`isaac_sim.sh start`, `WORLD=tb3_house`, 창 없이) + `sim.launch.py backend:=isaac`. 비교용 Gazebo Fortress 기록 셋 (실험-0022) |
| 상태 | **SLAM은 두 시뮬에서 같은 설정으로 통과.** Nav2 Isaac 판은 다시 하는 중 (첫 판은 무효 — 아래) |

## 왜 해 봤나

설정을 한 시뮬(Gazebo)의 기록에 맞춰 골랐다. 물리·센서 구현이 다른 두 번째 시뮬에서도 같은 설정이 맞으면
그 시뮬만의 우연을 맞춘 것이 아니라고 볼 수 있다 — 실기체로 가기 전에 할 수 있는 가장 싼 확인이다.

## 무엇을 했나

- Isaac 브리지는 SDF 월드의 상자 모델을 그대로 읽는다 — TB3 House(월드 모델 15개)를 Gazebo와 같은 자리에 띄웠다
- 같은 명령으로 지도 따기: `sim.launch.py backend:=isaac mode:=slam mapper:=cartographer` + `route_drive tb3_house --save`
- 위치 추정 비교: 기록을 재생하며 정답 지도(`map_check --write`) + Nav2 `localization_launch.py`(AMCL)를 돌려
  참값과의 차이를 1 s마다 쟀다. 같은 기록으로 Cartographer 순수 위치 추정(`-load_frozen_state`, 서브맵 3개 유지)도

## 결과

### SLAM (Cartographer, `config/cartographer_2d.lua` 그대로)

| 시뮬 | 정밀도·재현율 | 걸린 시간 |
| --- | --- | --- |
| Gazebo (실험-0022) | 99.0%·76.6% | 22.9분 |
| **Isaac** | **100.0%·77.2%** | 37.7분 (실시간 계수 약 0.7) |

설정을 하나도 바꾸지 않았다. Isaac 다리 오도메트리 배율(`gait_isaac.yaml`)만 백엔드에 따라 바뀐다.

### AMCL 설정 (정답 지도, Gazebo 기록 재생, 참값 대비 중앙 / p90)

| AMCL | 기록 1 | 기록 3 |
| --- | --- | --- |
| 지금 (`nav2_legged.yaml`, alpha 0.5·0.5·0.2) | 15.2 / 23.0 cm | 7.1 / 12.1 cm |
| alpha 모두 0.1 | 18.2 / 41.4 | 4.9 / 9.8 |
| 빔 180 → 333 | 15.3 / 22.9 | 7.1 / 12.0 |
| 갱신 2 cm·0.03 rad | 16.8 / 31.4 | 4.7 / 15.3 |
| 셋 합침 | 20.9 / 56.8 | 4.1 / 11.0 |

같은 기록에서 지금 설정을 다시 돌리면 15.2 / 23.0 cm (기록 1), 기록 2는 13.7 / 20.9 cm. alpha를 줄이면
오도메트리가 좋은 기록(3)에선 좋아지고 미끄러짐이 큰 기록(1, EKF 끝 오차 172 cm)에선 나빠진다 — **모든 기록에서
나은 설정은 없었다.** 지금 값을 둔다.

### Cartographer 순수 위치 추정

기록 3으로 만든 상태로 기록 1을 재생: 중앙 24.5 cm·p90 34.7 cm (지도 틀 = 지도-월드 정렬). 기록 2는 처음 자리를
못 잡아 9 m 어긋났다. AMCL보다 나빠 접었다.

### 틀에 대해 알게 된 것

EKF `/odom` 틀은 출발 때 로봇 방향이 아니라 거의 월드 방향으로 선다 (출발 직후 `/odom` 방향 = 참값 방향,
기록 셋에서 −0.9° / 0.4° / −3.6°). 그래서 SLAM 지도 틀도 월드에 가깝게 놓이고, 지도 원점의 방향은 출발 자세가
아니라 지도-월드 정렬(`map_check --align`)로 정해야 한다. 앞선 Nav2 판(실험-0022)의 원점 −1.3°는 그래서 조금
틀렸다.

### Nav2 (Isaac) — 첫 판 무효

목표 다섯이 모두 1분 안에 포기됐고 AMCL이 8 m 어긋났다. AMCL 로그에 지도를 1,138번 받았다 — 앞선 지도 따기
판의 Cartographer 노드가 같은 도메인에 남아 `/map`·`map→odom`을 계속 냈다. 시험 오염이라 버리고 다시 한다.

## 알게 된 것

- 같은 Cartographer 설정이 두 시뮬에서 같은 품질 — 설정이 한 시뮬에 맞춘 것이 아니다
- 위치 추정은 지도보다 오도메트리 품질에 더 묶인다. 같은 정답 지도로도 기록마다 중앙 5~15 cm
- 판 사이에 도메인을 정리하지 않으면 남은 노드가 다음 판을 망친다 (실험-0021에도 같은 기록)

## 한계·다음

- Isaac Nav2 다시
- 실기체: 같은 순서로 확인한다 — 조종으로 한 바퀴 기록, Cartographer 지도, 바닥 표시로 도착 오차 (메모 16)
