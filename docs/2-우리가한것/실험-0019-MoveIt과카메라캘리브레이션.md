---
id: exp-0019
title: 팔 MoveIt과 카메라 캘리브레이션 (시뮬)
type: reference
status: active
updated: 2026-10-07
tags: [experiment, moveit, arm, camera, calibration, gazebo]
related: [index-ours, pkg-moveit-config, pkg-perception, pkg-manipulation, exp-0004, exp-0009, exp-0020]
---

# 실험-0019 팔 MoveIt과 카메라 캘리브레이션

| 항목 | 값 |
| --- | --- |
| 날짜 | 2026-10-07 |
| 환경 | Gazebo Fortress, `rospider_room.sdf`, `ros2 launch rospider_bringup sim.launch.py mode:=nav` (지도 따기와 따로 돌리려고 `ROS_DOMAIN_ID=7`·`IGN_PARTITION=room2`), MoveIt 2 (Humble) |
| 상태 | **MoveIt 무작위 10/10 + 집기 3/3 (작업 자세), 캘리브레이션 통과** (fx 0.07%, RMS 0.108 px). Isaac: MoveIt 같음, 캘리브레이션 fx 0.2%·RMS 0.35 px (RMS 기준 넘음) |

## 왜 해 봤나

회의 4-5 "MoveIt", 4-7 "카메라 캘리브레이션". 공식 `robot_moveit_config`는 그대로는 안 돈다
(제어기 정의 없음, 그리퍼 관절 불일치, SRDF 오타, trac_ik 없음). 카메라는 내부 행렬을 시뮬 설정(수평 73.8°)에서
계산해 쓰고 있어, 영상만으로 풀어도 같은 값이 나오는지 — 실기체에서 할 절차가 시뮬에서 맞게 도는지 본다.

## 무엇을 했나

**MoveIt** (`rospider_moveit_config`): KDL·위치만 IK, 팔 제어기만, 가상 관절 없음(계획 틀 base_footprint),
시뮬 URDF. `moveit_check.py`가 가동 범위 ±1.5 rad 안 무작위 관절 목표 10개(`/check_state_validity`로 충돌 없는
것만)와, `arm_ik`로 손끝이 아래를 향하게 푼 바닥 블록 집기 자세 3개(앞, 왼쪽 앞, 오른쪽 앞)를 `/move_action`으로
계획·실행하고 `/joint_states`로 끝 각도를 잰다. 통과: 성공 코드 + 오차 0.03 rad 안.

**캘리브레이션** (`rospider_perception camera_calibration_check`): 방 월드 구석 3 m 위에 둔 체커보드(안쪽 모서리 8×6,
칸 30 mm)를 시뮬 계약 `/sim/set_model_pose`로 팔 카메라 앞 0.35~0.6 m에 무작위 자세(기울기 ±0.35 rad)로 30번 옮기며 찍는다.
OpenCV `findChessboardCornersSB` → `calibrateCamera`. 통과(계획 P8): fx·fy가 `camera_info`의 2% 안, 재투영 RMS < 0.3 px.

```bash
ros2 launch rospider_moveit_config move_group.launch.py
ros2 run rospider_moveit_config moveit_check.py --count 10
ros2 run rospider_perception camera_calibration_check --views 30 --seed 2
```

## 결과

MoveIt (기본 자세):

| 목표 | 결과 |
| --- | --- |
| 무작위 10 | **10/10**, 끝 오차 0.007~0.010 rad |
| 집기 앞 (0.20, 0, 0.0745) | 통과 0.004 rad |
| 집기 왼쪽·오른쪽 앞 (0.17, ±0.08) | **거부** — 목표 자세에서 앞발 `end_RF`·`end_LF`가 카메라 `depth_cam_link`와 겹친다 (OMPL "Unable to sample any valid states for goal tree") |

작업 자세(젠가처럼 앞다리를 옆·뒤로 벌림)에서 같은 집기 3개: **3/3**, 0.007~0.009 rad.

캘리브레이션:

| 판 | 모서리 찾은 영상 | RMS | fx / fy | cx / cy |
| --- | --- | --- | --- | --- |
| 정답 (`camera_info`) | — | — | 426.2 / 426.2 | 320.0 / 200.0 |
| 1차 (그림자 줄무늬, 고전 검출기, 옮긴 뒤 0.6 s) | 8/20 | 0.61 | 429.3 / 428.9 | 311.6 / 201.5 |
| 2차 (기다림 1.5 s) | 11/30 | 0.60 | 426.0 / 425.4 | 321.2 / 198.8 |
| 3차 (보드 그림자 끔·흰 면 발광) | 17/30 | 0.46 | 424.3 / 423.8 | 316.1 / 197.2 |
| **4차 (섹터 기반 검출기, seed 2)** | 16/30 | **0.108** | **426.0 / 425.9** | **319.7 / 199.5** |

Isaac 백엔드 (같은 명령, 같은 seed):

| 항목 | Isaac | Gazebo |
| --- | --- | --- |
| 계약 | 20/20 | 20/20 |
| MoveIt 무작위 | 10/10 (0.006~0.010 rad) | 10/10 |
| MoveIt 집기 (기본 자세) | 앞 통과, 옆 둘 거부 (같은 충돌) | 같음 |
| 캘리브레이션 | 15~16/30, **RMS 0.33~0.35 px**, fx 426.9~427.1 (0.2%) | 16/30, RMS 0.108 px, fx 426.0 |

Isaac은 초점 거리는 맞지만 RMS가 기준(0.3)을 조금 넘는다. 로그에 "DLSS가 320×200으로 그려 키운다"는 경고가 있어
안티에일리어싱을 꺼 봤지만(`SimulationApp anti_aliasing 0`, `/rtx/post/aa/op 0`) RMS가 그대로라 되돌렸다 — 원인 미확인.

## 알게 된 것

- MoveIt 충돌 검사가 실제 문제를 잡는다: 기본 자세에서 옆쪽 바닥 블록을 손끝 아래로 집으면 카메라가 앞발에 닿는다. 젠가 작업이 작업 자세(앞다리 벌림)로 바꾸는 이유와 같다. `arm_pick_node`는 MoveIt을 쓰지 않으니 이 검사를 하지 않는다
- 공식 그리퍼 제어 설정이 안 되는 이유: URDF mimic 관절은 MoveIt에서 능동 관절이 아니라 궤적에 `r_joint` 하나만 담기는데, 시뮬 제어기는 손가락 6개를 받는다
- 시뮬 영상에서 고전 검출기(`findChessboardCorners` + `cornerSubPix`, ROS `cameracalibrator`가 쓰는 것)는 RMS 0.44~0.6 px, 섹터 기반(`findChessboardCornersSB`)은 0.11 px. 둘을 섞으면 고전 쪽 한 장이 0.34 px로 끌어올렸다
- 얇은 판은 Gazebo(ogre2)에서 자기 그림자 줄무늬가 진다 — 모서리 검출이 실패한 주된 원인이었다. 보드 그림자를 끄고 흰 면을 스스로 빛나게 했다 (`rospider_room.sdf` `checkerboard`)
- 1·2차에서 cx가 8 px 어긋난 것은 영상 수가 적고(8~11장) 잡음이 큰 탓으로 보인다 (4차에서 0.3 px)

## 실기체 절차 (아직 안 함)

같은 보드를 인쇄해 판에 붙이고 (칸 30 mm를 자로 확인):

```bash
ros2 run camera_calibration cameracalibrator --size 8x6 --square 0.03 \
  --ros-args -r image:=/depth_cam/rgb/image_raw -r camera:=/depth_cam/rgb
```

화면의 X·Y·크기·기울기 막대가 다 찰 때까지 보드를 움직이고 CALIBRATE → COMMIT. 결과 fx를 시뮬 값(426.2, 수평 73.8° 가정)과 비교해
제품 사양(74°)과 위키(71°) 중 무엇이 맞는지 정한다 ([하드웨어](../3-사실과출처/하드웨어.md)).

## 한계

- 시뮬 카메라는 왜곡이 0이다 — 실기체에서는 왜곡 계수도 풀어야 한다
- 모서리를 못 찾은 영상이 절반 가까이다 (보드가 화면 밖으로 일부 나가거나 많이 기울었을 때)
- MoveIt은 팔만 (그리퍼는 `arm_pick_node`)
- Isaac 캘리브레이션 RMS가 Gazebo의 세 배다 (렌더링 차이로 보이나 미확인)
