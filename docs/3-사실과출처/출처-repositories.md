---
id: ref-repositories
title: 저장소
type: reference
status: active
updated: 2026-10-13
tags: [repo, source, code]
related: [index-sources, doc-facts, index-sources, pkg-sim, ref-hexapod-research]
---

# 저장소

## 공식

| 저장소 | 주소 | 받는 위치 | 커밋 |
| --- | --- | --- | --- |
| Hiwonder ROSpider | https://github.com/Hiwonder/ROSpider | `ws/hiwonder_rospider/` | **안 함** (`.gitignore`) |
| Hiwonder OpenClaw (ROSOrin Pro용 OpenClaw 통합: `openclaw_controller` + 스킬 7개) | https://github.com/Hiwonder/OpenClaw | 안 받음 (스킬을 ROSpider 토픽에 맞춰 옮길 때 참고, 메모 17) | **안 함** |
| 팀 공유판 (우리, 비공개) | https://github.com/donghee-ai/rospider-share | `dist/rospider-share/` (`tools/make_release.sh`가 만듦) | 그 저장소에만 (주 저장소는 `dist/` 제외) |

```bash
git clone https://github.com/Hiwonder/ROSpider.git ws/hiwonder_rospider
```

공식 뼈대 스택 사본: `ws_official/src/hiwonder/` — 위 클론의 `src/` 전체를 복사한 것 (2026-10-12, 커밋 `490080f`).
공식 패키지를 고치지 않고 시뮬에서 돌리는 작업 공간([ws_official](../../ws_official/README.md))이 빌드한다.
`.gitignore`로 빠진다. 복사할 때 클론에는 `simulations/rospider_description/rviz/view.rviz` 수정이 커밋 안 된
채 있었고, 사본에도 그대로 들어갔다.

```bash
cp -a ws/hiwonder_rospider/src ws_official/src/hiwonder
```

확인된 사실: 공개 브랜치는 `Jetson_Nano_ROS2` 하나뿐. 자세한 내용은
[docs/3-사실과출처/14-findings](../3-사실과출처/확인한사실.md) 3절.

### 패키지 이름과 경로 (커밋 `490080f`, 2026-06-15에서 실물 확인)

`package.xml`의 `<name>` 기준 25개. 경로는 `src/` 아래.

| 경로 | 패키지 |
| --- | --- |
| `app/` | `app` |
| `bringup/` | `bringup` |
| `competition/` | `competition` |
| `driver/` | `arm_kinematics` `arm_kinematics_msgs` `controller` `kinematics` `kinematics_msgs` `ros_robot_controller` `ros_robot_controller_msgs` `sdk` `servo_controller` `servo_controller_msgs` |
| `example/` | `example` |
| `interfaces/` | `interfaces` |
| `large_models/` | `large_models` `large_models_msgs` |
| `large_models_examples/` | `large_models_examples` |
| `navigation/` | `navigation` |
| `peripherals/` | `peripherals` |
| `simulations/` | `rospider_description` `robot_moveit_config` |
| `slam/` | `slam` |
| `xf_mic_asr_offline/` `xf_mic_asr_offline_msgs/` | 같은 이름 |

`driver/` `large_models/` `simulations/` 안은 패키지마다 같은 이름의 폴더다.
URDF 입구는 `simulations/rospider_description/urdf/rospider.xacro` (팔 5축 + 그리퍼),
launch는 `display.launch.py` `robot_description.launch.py` `rviz.launch.py`.

### 이 저장소에서 참조하는 파일

| 경로 | 무엇 |
| --- | --- |
| `src/simulations/rospider_description/` | URDF·메시 (시뮬 전부의 입력) |
| `src/driver/kinematics/kinematics/kinematics.so` | 보행 역기구학 (aarch64 전용) |
| `src/driver/arm_kinematics/.../forward_kinematics.so` | 팔 기구학 (CPython 3.10) |
| `src/driver/controller/config/ekf.yaml` | 상태 추정 설정 |
| `src/driver/controller/launch/rf2o_laser_odometry.launch.py` | 라이다 오도메트리 |
| `src/peripherals/config/lidar_filters_config.yaml` | 스캔 필터 |
| `src/peripherals/launch/imu_filter.launch.py` | IMU 보정·필터 |
| `src/peripherals/launch/include/ld19.launch.py` | 라이다 드라이버 설정 |
| `src/slam/config/slam.yaml` | slam_toolbox 설정 |
| `src/navigation/` | Nav2 설정 (아직 안 씀) |

## 외부 (빌드해서 쓰는 것)

| 저장소 | 주소 | 왜 |
| --- | --- | --- |
| rf2o_laser_odometry | https://github.com/MAPIRlab/rf2o_laser_odometry (`ros2` 브랜치) | Jazzy 바이너리가 없어 소스 빌드 |
| noVNC | https://github.com/novnc/noVNC | 원격 화면 |

## 참고만 한 것

| 저장소 | 주소 | 무엇 |
| --- | --- | --- |
| Hiwonder ArmPi-Ultra | https://github.com/Hiwonder/ArmPi-Ultra | 같은 패키지 구조의 팔 예제 |
