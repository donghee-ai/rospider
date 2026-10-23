---
id: pkg-sim-overlay
title: rospider_sim_overlay
type: package
status: active
updated: 2026-10-15
tags: [ros2, package, official, overlay, odometry, slam]
related: [index-official, pkg-virtual-hw, pkg-navigation, exp-0024, exp-0025]
---

# rospider_sim_overlay

공식 스택 위에 얹는 **우리 설정**. 공식 파일은 그대로 읽고 우리 yaml을 그 뒤에 겹치며, launch 인자로
켜고 끈다. 시뮬에서 공식보다 나은 것으로 확인된 것만 둔다 (확인은 [실험-0024](../../../docs/2-우리가한것/실험-0024-공식스택시뮬.md)).

| 인자 | 무엇 | 공식 | 근거 |
| --- | --- | --- | --- |
| `odom:=cmd` | 공식 `odom_publisher`(명령 속도 적분)를 켜고 EKF가 rf2o 대신 그것 + IMU 회전 속도만 쓴다 | rf2o + IMU (`controller/config/ekf.yaml`) | 걷는 몸에서 rf2o가 거리를 덜 센다. 예전 스택 다리 EKF와 같은 생각 (실험-0011·0016) |
| `odom:=leg` | **다리 오도메트리** (`leg_odometry`: 서보 펄스 → 공식 URDF 발끝 → 디딤 발끝 맞춤) + IMU 회전 속도로 EKF | rf2o + IMU | 직진 오차 공식 −35% → +10% (배율 전), 실험-0024. 실물에서도 같은 입력(명령 되울림)으로 돈다 |
| `odom:=gait` + `gait:=ours` | **시뮬용 보행 모드** — 예전 `rospider_locomotion/gait_node`가 다리를 궤적으로 직접 움직이고(명령 0이면 쉼) `/odom_gait`를 예전 `ekf_legged.yaml`로 EKF. 월드를 `sim_world.launch legs:=trajectory`로 띄워야 한다. 실물에는 못 쓴다 (실험-0026) |
| `slam:=cartographer` | 예전 스택 Cartographer 2D (`rospider_navigation`) | slam_toolbox | 실험-0022 |
| `slam_extra:=cartographer_corr` | 위 Cartographer 설정 뒤에 [config/cartographer_corr.lua](config/cartographer_corr.lua)를 덧붙임 — 실시간 상관 매칭 켬 (예전 설정은 걸음 명령 오도메트리를 믿게 꺼 둠) | — | 실험-0025 (시험 중) |
| `slam_extra:=cartographer_imu` | [config/cartographer_imu.lua](config/cartographer_imu.lua) — **IMU를 Cartographer에 직접** (`use_imu_data`, tracking_frame `imu_link`). 중력 방향으로 스캔을 세운 뒤 높이로 잘라, 몸이 숙여 바닥을 맞은 먼 빔을 지운다. 자이로는 회전 예측에도 쓴다 | — | 실험-0025 (공식 보행은 앞으로 약 1.2° 숙인 채 걷는다 — 기록 재생으로 전·후 비교) |
| `nav:=legged map:=…` | 표준 Nav2 + 예전 스택 `nav2_legged.yaml`(RPP·AMCL Omni·몸 반경 등) + `/cmd_vel` → `/controller/cmd_vel` 중계 | 공식 nav2_params + DWB | 실험-0011·0021·0023 (공식 launch는 제어기 설정을 덧씌울 수 없어 표준 launch로) |

| 파일 | 무엇 |
| --- | --- |
| `config/odom_calibrate_sim.yaml` | `odom_publisher` 보정값 — 공식 `calibrate_params.yaml`(실물 1.5 / 1.05)과 같은 키, 시뮬에서 잰 값 |
| `config/ekf_sim.yaml` | `odom:=cmd`의 EKF 입력 (공식 `ekf.yaml` 위에 겹침) |
| `config/ekf_leg.yaml` | `odom:=leg`의 EKF 입력 |
| `config/leg_odometry_sim.yaml` | 다리 오도메트리 시뮬 배율 (발 미끄러짐) |
| `config/*.lua` | `slam_extra:=<이름>`으로 예전 스택 Cartographer 설정 뒤에 붙일 줄 |

```bash
ros2 launch rospider_virtual_hw robot.launch.py official_ekf:=false
ros2 launch rospider_sim_overlay overlay.launch.py odom:=leg slam:=cartographer   # 지도 따기
ros2 launch rospider_sim_overlay overlay.launch.py odom:=leg nav:=legged map:=<지도.yaml>  # 자율주행
```

실기체에서는 덧씌우기를 끈 공식 설정부터 돌리고, 같은 시험으로 하나씩 켜 보며 필요한 것만 남긴다.

## 상위

[../../README.md](../../README.md)
