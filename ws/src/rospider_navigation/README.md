---
id: pkg-navigation
title: rospider_navigation
type: package
status: active
updated: 2026-10-07
tags: [ros2, package, navigation, slam, nav2]
related: [index-packages, exp-0011, exp-0016, pkg-bringup, worlds-licenses, exp-0018]
---

# rospider_navigation

위치 추정(EKF)·지도(slam_toolbox)·자율주행(Nav2) 설정과 launch. **실기체와 같은 체인**이고, 시뮬과 실기체의
차이는 `ekf_legged.yaml`·`slam_legged.yaml`·`nav2_legged.yaml`(다리 로봇용 덮어쓰기)에만 표시한다.
보통은 `rospider_bringup sim.launch.py mode:=odom|slam|nav`로 띄운다.

## launch

| 파일 | 띄우는 것 | 주요 인자 |
| --- | --- | --- |
| `localization.launch.py` | laser_filters → `/scan`, imu_filter_madgwick → `/imu`, rf2o, EKF → `/odom` + TF `odom→base_footprint` | `use_sim_time`, `rviz`, `legged_ekf` (기본 true) |
| `slam.launch.py` | slam_toolbox → `/map` + TF `map→odom` | `use_sim_time`, `lifecycle` |
| `navigation.launch.py` | map_server + AMCL + Nav2 (Rotation Shim + RPP) | `map` (기본 `maps/room.yaml`), `params` |

| 방향 | 이름 | 타입 |
| --- | --- | --- |
| 구독 | `/scan_raw`, `/imu_corrected`, `/odom_gait` | LaserScan, Imu, Odometry |
| 발행 | `/scan`, `/imu`, `/odom`, `/map` | LaserScan, Imu, Odometry, OccupancyGrid |
| 액션 | `/navigate_to_pose` | `nav2_msgs/NavigateToPose` |

## 도구 (시뮬 참값 비교)

| 실행파일 | 무엇 |
| --- | --- |
| `odom_check` | `/odom` 대 참값: 제자리 회전·직진·옆걸음 |
| `map_check 지도.yaml 월드.sdf` | 지도 점유 칸 대 월드 상자 (유령 비율·면 덮음) |
| `map_check 지도.yaml --world 월드.sdf \| --reference 정답.yaml [--start x y yaw]` | 정밀도·재현율 (10 cm 안) |
| `route_drive <길 이름> [--save 경로]` | `routes/<이름>.yaml` 웨이포인트를 참값으로 걸어 지도를 따고 저장 (조종을 대신함) |

## 지도·길

| 파일 | 무엇 |
| --- | --- |
| `maps/room.{yaml,pgm}` | 방 월드 지도 (실험-0011) |
| `maps/aws_small_house_reference.*` | AWS Small House 공개 지도 (MIT-0) — `map_check --reference` 정답 |
| `routes/tb3_house.yaml` | TB3 House 지도 따기 길 (방 다섯, 고리 닫기) |

```bash
ros2 launch rospider_bringup sim.launch.py world:=tb3_house mode:=slam x:=-1.0 y:=0.45
ros2 run rospider_navigation route_drive tb3_house --save ~/maps/tb3_house
ros2 run rospider_navigation map_check ~/maps/tb3_house.yaml \
  --world $(ros2 pkg prefix rospider_gazebo)/share/rospider_gazebo/worlds/rospider_tb3_house.sdf --start -1.0 0.45 0
```

## 상위

[../README.md](../README.md)
