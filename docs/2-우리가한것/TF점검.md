---
id: doc-tf-check
title: TF 점검 — 센서 틀이 URDF와 맞는가, 누가 어떤 TF를 내는가
type: reference
status: active
updated: 2026-10-12
tags: [tf, urdf, ros2, sensors]
related: [index-ours, doc-urdf-changes, exp-0017, doc-environment, pkg-sim-description, exp-0018, exp-0022, exp-0023, pkg-navigation]
---

# TF 점검

회의 4 "TF를 확인한다". 두 백엔드(Gazebo·Isaac)가 같은 TF 트리를 갖는지, 센서 틀의 값이
URDF(래퍼 xacro → 시뮬 URDF)와 맞는지 봤다. 2026-10-07, Isaac 백엔드에서 잼 (Gazebo도 같은
`robot_state_publisher`·같은 URDF라 트리가 같다).

## 누가 무엇을 내나

| TF | 내는 노드 | 비고 |
| --- | --- | --- |
| `map → odom` | `mode:=slam`이면 slam_toolbox 또는 Cartographer (`mapper:=toolbox\|cartographer`), `mode:=nav`이면 AMCL | `mode:=odom`이면 없다. Cartographer는 `provide_odom_frame = false`라 `map → odom`만 낸다 (`rospider_navigation/config/cartographer_2d.lua`) |
| `odom → base_footprint` | `robot_localization` EKF (`rospider_navigation localization.launch.py`) | 다리 오도메트리 + IMU (실험-0011, 0016) |
| `base_footprint → …` 링크 52개 | `robot_state_publisher` (`/joint_states` 29축) | 고정 관절은 `/tf_static` |

**백엔드는 TF를 내지 않는다.** 시뮬 참값(`/sim/ground_truth`)은 TF 트리에 넣지 않는다 — 실기체와 같은 트리를 지킨다.

![TF 트리 (view_frames)](실행방법/images/20-tf-tree.png)

다시 그리기:

```bash
ros2 run tf2_tools view_frames -o frames && dot -Tpng frames.gv -o tf-tree.png
ros2 run tf2_ros tf2_echo base_footprint lidar_frame
```

## 센서 틀 값 — tf2_echo 대 URDF 순기구학

팔은 모든 관절 0 (서 있는 자세). URDF 값은 시뮬 URDF의 관절 `origin`을 이어 곱해 따로 셈 (같은 표의 오른쪽).

| 틀 | tf2_echo xyz [m] | tf2_echo rpy [°] | URDF 사슬 | URDF xyz·rpy |
| --- | --- | --- | --- | --- |
| `base_link` | (0, 0, 0.1161) | (0, 0, 0) | base_joint | 같음 |
| `lidar_frame` | (0.1016, 0.0002, 0.1512) | (0, −0.06, 0.04) | base_joint / lidar_link_joint / lidar_frame_joint | 같음 |
| `imu_link` | (0.0048, 0.0112, 0.1104) | (0, 0, **−90**) | base_joint / imu_joint | 같음 |
| `depth_cam_lens` | (0.0227, 0.0013, 0.4680) | (−180, −89.18, −180) | … joint1~4 / camera_connect / depth_cam / depth_cam_lens_joint | 같음 (0.1 mm·0.01° 안) |

- IMU의 −90°(yaw)는 **URDF 관절(`imu_joint`)에만** 있다. 두 백엔드 모두 IMU를 `imu_link`에 달아 그 틀로 낸다 (`frame_id: imu_link`) — 회전을 따로 보정하는 코드는 없다
- 라이다는 몸 중심 앞 10.2 cm, 피치 −0.06°·요 0.04° (공식 URDF 값 그대로)
- 카메라는 팔 끝(`depth_cam_link` 앞 7 mm 렌즈)에 달려 있어 팔 자세에 따라 움직인다. 팔이 0이면 위를 본다 (피치 −89°)

## 짚어 둘 것

- `base_footprint`는 `base_link`보다 **0.116 m 아래**다. 공식 기본 자세(발끝 z −70 mm)로 서면 `base_footprint`는 바닥보다 약 5 cm **아래**에 온다 (참값 z: Gazebo −0.049, Isaac −0.046 m). 이름과 달리 "바닥 위 몸 투영"이 아니다 — 공식 URDF가 그렇다. 2D 내비게이션(지도·코스트맵)에는 영향이 없다. 실기체 원점 정의는 미확인
- EKF `/odom` 틀은 출발 때 로봇 방향이 아니라 거의 **월드 방향**으로 선다. 그래서 SLAM 지도 원점의 방향은 출발 자세가 아니라 지도-월드 정렬(`map_check --align`)로 정한다 ([실험-0023](실험-0023-Isaac교차검증과위치추정.md) "틀에 대해 알게 된 것")
- 모든 센서 메시지의 `frame_id`가 계약대로다: `/scan_raw` lidar_frame, `/imu_corrected` imu_link, 카메라 셋 depth_cam_lens (`ros2 run rospider_bringup contract_check`)

## 관련

- [URDF수정기록](URDF수정기록.md) — 렌즈 링크를 왜 덧붙였나
- [실험-0017](실험-0017-아이작백엔드계약.md) — Isaac 백엔드 계약
