---
id: pkg-imu-calib-port
title: imu_calib (apply_calib 대역)
type: package
status: active
updated: 2026-10-12
tags: [ros2, package, imu, official]
related: [index-official, pkg-virtual-hw]
---

# imu_calib — `apply_calib` 대역

공식 `peripherals/launch/imu_filter.launch.py`가 `imu_calib` 패키지의 `apply_calib`를 부른다
(`ros_robot_controller/imu_raw` → `imu_corrected`, 보정 파일 `peripherals/config/imu_calib.yaml`).
그 패키지는 공식 저장소에 없고 apt에도 없다. 공개된 ROS 2 포트(Nathan85001/imu_calib `ros2`)는 보정 파일
키가 `accel_bias`·`accel_scale`이라 공식 파일(`SM`·`bias`)을 못 읽는다 — 공식 이미지에 든 포트는 다른 것이다
(미확인).

그래서 원본 dpkoch/imu_calib(ROS 1)의 계산을 그대로 다시 썼다.

- 가속도: `SM · raw − bias` (SM 행 우선 9개)
- 자이로: 처음 `gyro_calib_samples`(기본 100)개 평균을 편향으로 빼고, 그동안은 내지 않는다

| 방향 | 이름 | 타입 |
| --- | --- | --- |
| 구독 | `raw` | `sensor_msgs/Imu` |
| 발행 | `corrected` | `sensor_msgs/Imu` |

파라미터 `calib_file`, `calibrate_gyros`(true), `gyro_calib_samples`(100), `queue_size`(5).

## 상위

[../../README.md](../../README.md)
