# ROSpider 시뮬 공유판 — 센서 · TF · 이동 조작 · SLAM · Nav2

Hiwonder ROSpider(헥사포드 18축 + 팔 6축)의 **공식 ROS 2 프로그램을 한 줄도 고치지 않고** Gazebo 가상 로봇 위에서
돌리는 작업 공간입니다. 실물과 다른 것은 하드웨어 드라이버 셋(STM32 보드·LD19 라이다·Aurora 카메라)과 aarch64
바이너리의 실행 위치뿐입니다. 실물이 오면 이 셋만 진짜 드라이버로 바꿉니다.

이 공유판의 범위는 **레이저·IMU·카메라 토픽, TF, RViz, 이동 조작, 지도 그리기(SLAM), 길찾기(Nav2)** 입니다.
팔·IK·집기·선 추종·비전 앱·MoveIt·Isaac은 이번 공유에서 뺐습니다 (뼈대는 같아 나중에 얹을 수 있습니다).

| 구성 | 판 |
| --- | --- |
| 호스트 | Ubuntu 22.04/24.04 + Docker + NVIDIA 드라이버 (GPU 없으면 compose의 `deploy:` 블록을 지움) |
| 컨테이너 | Ubuntu 22.04, **ROS 2 Humble**, **Gazebo Fortress** (ignition-gazebo 6.18, ros_gz, ign_ros2_control), Nav2, slam_toolbox, Cartographer, robot_localization, madgwick, laser_filters, CycloneDDS |
| 공식 소스 | Hiwonder/ROSpider `Jetson_Nano_ROS2` 커밋 `490080f` (fetch_sources.sh 가 받음) |
| 실기체 | 같은 22.04 + Humble (공식 위키 기준). 실물은 아직 검증 전 — 아래 "실물에서 확인할 것" |

---

## 1. 구조

```
dist/rospider-share/
├── docker/                 개발 이미지(Dockerfile) + 공식 예제 의존(Dockerfile.official) + ARM64 .so 서버(Dockerfile.so)
│                           docker-compose.yml, run.sh, host-dds-lan-block.sh(LAN 멀티캐스트 차단)
├── ws/src/                 공식 스택이 빌려 쓰는 우리 패키지
│   ├── rospider_interfaces     시뮬 계약 메시지 (ModelPoses, SetModelPose …)
│   ├── rospider_sim_client     참값·순간이동 클라이언트 (채점·시험 도구용, 실물엔 없음)
│   ├── rospider_sim_description  시뮬 URDF — 공식 URDF를 include 하는 래퍼 xacro + make_sim_urdf + 질량·관절 한계
│   ├── rospider_gazebo         월드(room·terrain·tb3_house·aws_small_house), 브리지, 시뮬 서비스
│   ├── rospider_navigation     Cartographer·Nav2·EKF 설정, 길 파일, 지도, 채점 도구(map_check·nav_check)
│   ├── rospider_description →  (fetch_sources.sh) 공식 URDF·메시 링크
│   └── rf2o_laser_odometry     (fetch_sources.sh) 공식이 쓰는 레이저 오도메트리
├── ws_official/src/
│   ├── hiwonder/               (fetch_sources.sh) 공식 패키지 25개 사본 — 고치지 않는다
│   ├── rospider_virtual_hw     가상 하드웨어: 시뮬 보드(SDK Board 대역)·LD19 대역·Aurora 대역·.so 원격 실행, launch, 시험 도구
│   ├── imu_calib               공식 이미지에만 있는 imu_calib apply_calib 의 대역 (원본 dpkoch 계산)
│   └── rospider_sim_overlay    공식 위에 얹는 우리 설정 (다리 오도메트리, Cartographer, 다리 로봇 Nav2) — launch 인자로 켜고 끔
└── docs/                   실행환경, URDF 수정 기록, TF 점검, 하드웨어 사실, 문서 규칙
```

ROS 쪽 흐름 (공식 노드는 모두 시스템 시각, 도메인 17):

```
Gazebo(/sim/*) ─ 가상 하드웨어 ─→ 공식 드라이버 토픽 ─→ 공식 노드 ─→ (덧씌우기) ─→ 지도·길찾기
  /sim/imu      sim_board         /ros_robot_controller/imu_raw → imu_calib → madgwick /imu
  /sim/scan     ld19_sim          /scan_raw → laser_filters /scan → rf2o /odom_rf2o → EKF /odom
  /sim/camera   aurora_sim        /depth_cam/rgb|depth/*
  관절          sim_board         서보 펄스 ↔ /controller_manager/servo_states, /joint_states → TF
```

---

## 2. 설치 (처음 한 번)

```bash
# 1) 외부 소스 받기 (공식 소스 361 MB, rf2o). AWS 집 월드까지 받으려면 --aws
bash fetch_sources.sh

# 2) qemu binfmt (x86 호스트에서 ARM64 .so 서버를 돌리기 위해, 한 번)
docker run --privileged --rm tonistiigi/binfmt --install arm64

# 3) 이미지 빌드 (10~30분)
cd docker
./run.sh build              # 개발 이미지 rospider-dev:humble
./run.sh official-build     # 공식 이미지 rospider-official:humble + .so 서버 이미지

# 4) (권장) 컨테이너가 network_mode: host 라 DDS·Gazebo 멀티캐스트가 LAN으로 나간다 — 호스트에서 막는다
sudo ./host-dds-lan-block.sh apply      # 재부팅 후 유지: host-dds-lan-block.service 머리 주석

# 5) 컨테이너 들어가서 빌드
./run.sh official
#   [컨테이너]
cd ~/ws && colcon build --symlink-install && source install/setup.bash
cd ~/ws_official && colcon build --symlink-install --packages-skip xf_mic_asr_offline
source install/setup.bash
```

빌드 뒤 매번 셸에서:

```bash
source ~/ws/install/setup.bash && source ~/ws_official/install/setup.bash
T=~/ws_official/src/rospider_virtual_hw/tools
```

---

## 3. 띄우기

```bash
$T/stack.sh world                              # 가상 세계 (room). 집: world:=tb3_house x:=-1.0 y:=0.45
$T/stack.sh robot                              # 공식 로봇 스택 (약 40 s). 로그 /tmp/robot.log
python3 $T/walk_check.py --vx 0.03 --seconds 3 # 한 번 걸으면 공식 기본 자세로 선다
$T/stack.sh stop                               # 전부 끄기
```

화면: `docker exec -u root rospider-official $T/view.sh start <비밀번호>` → 브라우저 `http://<서버>:6080/go.html`
(가상 화면 :99 + VNC + Gazebo 창 + RViz). 창을 더 띄울 땐 `DISPLAY=:99`를 붙인다.

| 명령 | 무엇 |
| --- | --- |
| `DISPLAY=:99 rviz2 -d ~/ws_official/src/rospider_virtual_hw/config/view.rviz &` | 로봇·레이저·카메라 (고정 틀 odom) |
| `DISPLAY=:99 ros2 launch slam rviz_slam.launch.py &` | 공식 SLAM 화면 |
| `DISPLAY=:99 ros2 launch navigation rviz_navigation.launch.py &` | 공식 길찾기 화면 (2D Pose Estimate → 2D Goal Pose) |

---

## 4. 센서 · TF

| 센서 | 토픽 | 주기 | 틀 |
| --- | --- | --- | --- |
| IMU 원시 → 보정 → 자세 | `/ros_robot_controller/imu_raw` → `/imu_corrected` → `/imu` | 50 Hz | `imu_link` (몸통에 yaw −90°, 공식 URDF) |
| 레이저 원시 → 필터 | `/scan_raw` → `/scan` (0.2~15 m, 뒤 120° 없음) | 10 Hz | `lidar_frame` (몸 중심 앞 10.2 cm) |
| 카메라 컬러·깊이 | `/depth_cam/rgb/image_raw`, `/depth_cam/depth/image_raw`(16UC1 mm) + camera_info | 12 Hz | 팔 끝 — 팔 자세에 따라 움직임 |
| 관절·서보 | `/joint_states`, `/controller_manager/servo_states` | 20·50 Hz | — |
| 참값 (시뮬 전용) | `/sim/ground_truth` | 50 Hz | 채점용, TF에 넣지 않음 |

```bash
ros2 topic hz /scan
ros2 topic echo --once /imu --field linear_acceleration     # 서 있으면 z ≈ 9.8
ros2 run tf2_ros tf2_echo base_footprint lidar_frame        # 레이저 장착 위치
ros2 run tf2_tools view_frames -o /tmp/frames               # TF 트리 그림
```

TF 트리: `map →(SLAM/AMCL) odom →(EKF) base_footprint → base_link → {lidar_frame, imu_link, 다리 6, 팔 → 카메라}`.
`map → odom`은 SLAM이나 AMCL을 켰을 때만 생긴다. `base_footprint`는 서 있을 때 바닥 5 cm 아래다 (공식 URDF 정의).
센서 틀 값이 URDF와 맞는지는 `docs/TF점검.md`.

---

## 5. 이동 조작

| 명령 | 무엇 |
| --- | --- |
| `ros2 launch peripherals teleop_key_control.launch.py` | 공식 키보드 조종 |
| `ros2 topic pub -r 10 /controller/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.03}}"` | 직진 |
| `ros2 topic pub --once /controller/cmd_vel geometry_msgs/msg/Twist "{}"` | **정지** (공식 걷기 노드는 명령 시간 제한이 없어 꼭 보낸다) |
| `ros2 run example tripod_gait` / `ripple_gait` / `height_adjustment` / `posture_adjustment` | 공식 걸음·자세 예제 |
| `ros2 service call /controller/set_pose_1 kinematics_msgs/srv/SetPose1 "{pose: 'SLAM_POSE', duration: 2.0}"` | 공식 내장 자세 (`DEFAULT_POSE` 70 mm, `SLAM_POSE` 100 mm) |

속도 이름은 **`/controller/cmd_vel`** (`/cmd_vel` 아님). 공식 한계: 앞뒤 ±0.12, 옆 ±0.10 m/s, 회전 ±0.6 rad/s.

---

## 6. 지도 그리기 (SLAM)

```bash
# 공식 그대로 (slam_toolbox, 공식 설정)
ros2 launch slam slam_base.launch.py use_sim_time:=false enable_save:=false
# 우리 덧씌우기 (다리 오도메트리 + Cartographer) — 로봇을 official_ekf:=false 로 띄운 뒤
$T/stack.sh robot official_ekf:=false
$T/stack.sh overlay odom:=leg slam:=cartographer          # slam_extra:=cartographer_imu 면 IMU 직접 입력(시험 중)
# 돌아다니기: 키보드, 또는 집 월드의 정해 둔 길 (시뮬 참값으로 운전)
python3 $T/cmd_relay.py &  &&  ros2 run rospider_navigation route_drive tb3_house
# 저장·채점 (채점은 시뮬 전용)
ros2 service call /finish_trajectory cartographer_ros_msgs/srv/FinishTrajectory "{trajectory_id: 0}"
ros2 run nav2_map_server map_saver_cli -f ~/ws_official/maps_mine
ros2 run rospider_navigation map_check ~/ws_official/maps_mine.yaml \
  --world $(ros2 pkg prefix rospider_gazebo)/share/rospider_gazebo/worlds/rospider_tb3_house.sdf --start -1.0 0.45 0 --align
```

## 7. 길찾기 (Nav2)

```bash
# 공식 그대로 (DWB; TEB는 Humble에 없음)
ros2 launch /home/ubuntu/ros2_ws/src/navigation/launch/include/bringup.launch.py \
  map:=<지도.yaml> use_teb:=false use_sim_time:=false rtabmap:=false use_namespace:=false autostart:=true
# 우리 덧씌우기 (다리 오도메트리 + 다리 로봇 Nav2 설정)
$T/stack.sh robot official_ekf:=false
$T/stack.sh overlay odom:=leg nav:=legged map:=$(ros2 pkg prefix rospider_navigation)/share/rospider_navigation/maps/tb3_house.yaml
# 목표: RViz 2D Goal Pose, 또는
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose "{pose: {header: {frame_id: map}, pose: {position: {x: 1.0, y: 0.0}, orientation: {w: 1.0}}}}"
# 집 월드 다섯 목표 자동 채점 (시뮬 전용)
ros2 run rospider_navigation nav_check tb3_house --map-origin -1.0 0.45 0
```

---

## 8. 가상 로봇에서 확인된 것 (2026-10-13, TB3 House, 같은 길·같은 채점)

| | 공식 그대로 | 공식 + 덧씌우기 |
| --- | --- | --- |
| 지도 정밀도·재현율 (3판 평균) | 16% · 32% | 57% · 49% |
| 길찾기 5곳 도착 / 10 cm 안 | 0/5 (2판) | 5/5, 2~3/5 (3판) |
| 원인 | 레이저 오도메트리가 걷는 몸에서 실제의 65%만 셈, 공식 Nav2 설정이 다리 로봇 속도에서 경로를 못 만듦 | 다리 오도메트리(서보 펄스 → 디딤 발끝) + Cartographer + 다리 로봇 Nav2 설정 |

숫자는 모두 가상 로봇 결과입니다. 자세한 기록은 원 저장소 `docs/2-우리가한것/실험-0024·0025`.

## 9. 알려진 문제 · 실물에서 확인할 것

- 공식 `/joint_states`·TF의 **오른쪽 가운데 다리**가 거울처럼 뒤집혀 보인다 (공식 설정 두 파일의 부호 불일치). 걷기는 정상
- 공식 Nav2(DWB)는 다리 로봇 속도(초당 4~5 cm)에서 "유효 경로 없음"으로 포기한다 → 덧씌우기 설정 사용
- 공식 보행은 가상 로봇에서 앞으로 약 1.2° 숙인 채 걷는다 (공식 자세 정의는 수평). 먼 레이저 빔이 바닥을 맞는다
- 시작 동작 파일(`.d6a`)·색 값 파일·시스템 이미지는 저장소에 없다 (실물 이미지에만)
- 실물 미확인: IMU 칩, 라이다 드라이버의 각도 기준, 카메라 사양(두 출처가 다름), 걷는 속도 보정값(공식 1.5/1.05 vs 시뮬 1.8~2.0)
- 컨테이너가 `network_mode: host`라 DDS·Gazebo 멀티캐스트가 LAN으로 나간다 → `host-dds-lan-block.sh apply`. 실기체를 LAN으로 붙일 땐 `remove`

## 10. 시뮬레이터

주 시뮬레이터는 **Gazebo Fortress**입니다 (실기체와 같은 Humble과 짝, ros2_control·Nav2·SLAM이 그대로 붙음). Isaac Sim은 교차 검증용 두 번째 백엔드, MuJoCo는 보류 — 둘 다 이 공유판에 없습니다.

## 11. 규칙

공식 파일(`ws_official/src/hiwonder/`)은 고치지 않는다. 바꿀 것은 덧씌우기(`rospider_sim_overlay`)나 가상 하드웨어에 둔다.
문서 양식·커밋 규칙은 `docs/규칙.md`.
