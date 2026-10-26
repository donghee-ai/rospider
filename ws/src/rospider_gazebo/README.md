---
id: pkg-gazebo
title: rospider_gazebo
type: package
status: active
updated: 2026-10-26
tags: [ros2, package, gazebo, simulation]
related: [index-packages, pkg-sim-description, pkg-sim-client, pkg-bringup, worlds-licenses, pkg-interfaces, pkg-isaac]
---

# rospider_gazebo

Gazebo Fortress 백엔드. 백엔드 계약(아래)을 내는 것이 일이다 — 작업 코드는 Gazebo를 모른다.
보통은 `ros2 launch rospider_bringup sim.launch.py`로 띄운다.

## 백엔드 계약 (Isaac도 같다)

| 방향 | 이름 | 타입 | 여기서 내는 것 |
| --- | --- | --- | --- |
| 발행 | `/clock` | Clock | 브리지 |
| 발행 | `/joint_states` (29축) | JointState | joint_state_broadcaster |
| 발행 | `/imu_corrected` 50 Hz `imu_link` | Imu | `imu_lowpass_node` (250 Hz 5개 평균 + 정지 자이로 편향 빼기) |
| 발행 | `/scan_raw` 500빔 10 Hz `lidar_frame` | LaserScan | 브리지 |
| 발행 | `/depth_cam/rgb/image_raw`·`camera_info`·`/depth_cam/depth/image_raw` 640×400 `depth_cam_lens` | Image·CameraInfo | 브리지 |
| 액션·구독 | `/{leg,arm,gripper}_controller/follow_joint_trajectory`·`joint_trajectory` | JTC | gz_ros2_control |
| 발행 | `/sim/ground_truth`, `/sim/model_poses` | Odometry, ModelPoses | `sim_services_node` |
| 서비스 | `/sim/set_model_pose`, `/sim/grasp_assist` | SetModelPose, GraspAssist | `sim_services_node` (`ign service`·`ign topic`) |

점검: `ros2 run rospider_bringup contract_check`.

## launch 인자 (`gazebo.launch.py`)

| 이름 | 기본값 | 뜻 |
| --- | --- | --- |
| `world` | `worlds/rospider_empty.sdf` | 월드 SDF |
| `gui` | `true` | Gazebo 창 |
| `x`, `y`, `z`, `yaw` | 0, 0, 0.20, 0 | 스폰 자리 |

## 월드 (`worlds/`, 출처 [worlds/README.md](worlds/README.md))

| 이름 (`world:=`) | 무엇 |
| --- | --- |
| `room` | 8×8 m 방 + 기둥 4 + 젠가 9 + 탑 자리 네모 |
| `empty`, `terrain` | 빈 바닥, 험지 시험장 (계단·단·경사) |
| `tb3_house` | TurtleBot3 House (Apache-2.0), 스폰 `x:=-1.0 y:=0.45` |
| `stairs_house` | 계단 있는 2층 집 (`tools/make_house.py`), 스폰 `x:=2.0 y:=3.5` — 계단 15 cm × 10단 |
| `aws_small_house` | AWS Small House (MIT-0). 먼저 `tools/fetch_aws_small_house.sh` (모델 83 MB, git 밖) |

## 도구

| 실행파일·파일 | 무엇 |
| --- | --- |
| `gz_check`, `terrain_test` | 토픽 수신량·빈 영상 점검, 험지 줄마다 걷기 판정 |
| `tools/import_tb3_house.py`, `tools/import_aws_small_house.py` | 외부 월드 → 우리 Fortress 월드 |
| `tools/stop_sim.sh`, `tools/show_jenga.sh` | 남은 시뮬 정리, 젠가 보기 |

## 상위

[../README.md](../README.md)
