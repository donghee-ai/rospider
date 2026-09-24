---
id: ref-repositories
title: 저장소
type: reference
status: active
updated: 2026-09-22
tags: [repo, source, code]
related: [index-sources, doc-facts, index-sources, pkg-sim, ref-hexapod-research]
---

# 저장소

## 공식

| 저장소 | 주소 | 받는 위치 | 커밋 |
| --- | --- | --- | --- |
| Hiwonder ROSpider | https://github.com/Hiwonder/ROSpider | `ws/hiwonder_rospider/` | **안 함** (`.gitignore`) |

```bash
git clone https://github.com/Hiwonder/ROSpider.git ws/hiwonder_rospider
```

확인된 사실: 공개 브랜치는 `Jetson_Nano_ROS2` 하나뿐. 자세한 내용은
[docs/3-사실과출처/14-findings](../3-사실과출처/확인한사실.md) 3절.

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
