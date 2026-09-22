---
id: exp-0002
title: 실기체와 같은 센서 체인으로 상태 추정·SLAM
type: reference
status: active
updated: 2026-09-22
tags: [experiment, sensor, ekf, slam, lidar]
related: [index-experiments, doc-findings, guide-simulation-ko, pkg-sim]
---

# EXP-0002 실기체와 같은 센서 체인으로 상태 추정·SLAM

| 항목 | 값 |
| --- | --- |
| 날짜 | 2026-09-21 ~ 2026-09-22 |
| 환경 | 도커 Ubuntu 24.04 + ROS 2 Jazzy, Gazebo 창고 월드 |
| 상태 | 완료 |

## 왜 해 봤나

공식 저장소에 상태 추정 설정(EKF·rf2o·IMU 필터)이 들어 있는데, 그게 실제로 무엇을 믿고
도는지는 돌려 봐야 알 수 있었다. 실기체가 오기 전에 구조를 파악해 두려고.

## 무엇을 했나

공식 체인을 시뮬에 그대로 옮겼다.

```
/scan_raw → laser_filters(0.2~15 m + 각도 크롭) → /scan → rf2o ─┐
                                                                ├ ekf_node → /odom + TF
/imu_corrected → imu_filter_madgwick → /imu ───────────────────┘
```

센서 값도 실기체 사양(LD19 450점 0.8°, IMU 50 Hz)에 맞췄다.

## 결과

25초 직진, Gazebo 실제 위치와 비교.

| | 이동 거리 | 오차 |
| --- | ---: | ---: |
| 실제 | 1.330 m | — |
| EKF `/odom` | 1.350 m | +1.5% |
| rf2o 원본 | 1.371 m | +3.1% |

SLAM(slam_toolbox)으로 24.6 × 24.4 m 지도(5 cm 격자), 점유 4,731칸.

## 알게 된 것

- 공식 EKF는 **rf2o의 vx·vyaw + IMU의 yaw·vyaw**만 쓴다. 다리 오도메트리는 없다
- 공식 `laser_filters`가 0.2 m 미만을 버리는 이유는 **자기 다리 반사**다.
  이 필터를 빼면 오차가 −29%까지 벌어졌다
- 실기체 라이다는 뒤쪽 120°를 드라이버가 버린다. 앞 240°만 본다

## 막힌 곳

19건을 [guide/ko/SIMULATION.md](../guide/ko/SIMULATION.md) "막힌 곳" 표 27~45번에 기록했다.
특히 Jazzy의 slam_toolbox는 lifecycle 노드라 공식(Humble) 런치 방식으로는 조용히 멈춘다.

## 한계

- **24.04/Jazzy 기준**이다. 22.04/Humble로 옮기면 slam_toolbox 동작 방식부터 달라진다
- 시뮬 라이다는 자기 하우징을 봐서 최소 거리만 0.05 m로 뒀다 (사양은 0.02 m)
- 각도 크롭의 기준각은 "정면이 0°"라는 가정이다. 실물로 확인해야 한다
