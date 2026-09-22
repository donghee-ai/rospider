---
id: doc-findings
title: 확인한 사실
type: reference
status: active
updated: 2026-09-22
tags: [findings, urdf, sensor, simulation, purchase]
related: [doc-hardware, doc-kit-comparison, doc-controller-comparison, doc-localization-plan, doc-simulation, guide-simulation-ko, index-reference]
---

# 14. 확인한 사실

**직접 열어 보거나 돌려 보고 확인한 것만 적는다.** 계획·추천·일정은 여기 없다.
각 행에 어떻게 확인했는지를 함께 적는다. 확인하지 못한 것은 "미확인"으로 남긴다.

---

## 1. 제품·구매

| 사실 | 값 | 어떻게 확인했나 |
| --- | --- | --- |
| 키트 등급 | 4종 (Starter 799.99 / Standard 899.99 / Advanced 959.99 / Ultimate 999.99 USD) | 상점 상품 데이터(변형 24개), 2026-09-19 조회 |
| 등급 간 차이 | 카메라와 음성 모듈만 다름 | 포장 목록 이미지 4장 판독 |
| 본체 구성 | 네 등급 이미지가 같은 렌더 | 같은 이미지 4장 |
| 제품 무게 | 3.2 kg ("Product weight 3.2 KG (Ultimate Kit)") | 상품 페이지 사양표 |
| 다리 서보 | HX-35HM, 개당 **71 g**, 35 kg·cm | Hiwonder 제품 페이지 사양표 |
| 팔 서보 | HTS-20H 계열, 개당 **58 g** | 같은 출처 |
| 컨트롤러 추가금 | RPi5 +290 / Jetson Nano +360 / Orin Nano Super +600 / Orin NX Super +900 USD | 상품 데이터 |
| 컨트롤러별 위키 | 3종(Orin·Nano·RPi5)의 **목차가 사실상 같음** | 위키 3판 목차 대조 |
| 위키 명시 Python | jetson_nano 3.6 / jetson_orin 3.10 / rpi5 3.11 | 위키 11장 |

**미확인**: 팔·라이다·배터리가 전 등급 공통인지, "Without Controller" 구성품,
시스템 이미지 단독 제공 여부, 번역·영상화 허락, 배터리·컨트롤러 실제 무게.

## 2. 공식 교재 분량

| 항목 | 값 |
| --- | ---: |
| 장 | 11 |
| 절 | 73 |
| 단어 | 110,799 |
| 이미지 | 888 |
| 코드 블록 | 1,414 |

장별 내역은 [12-localization-plan](12-localization-plan.md). HTML 본문에서 셌고 단어 수에는
코드 속 영단어가 포함된다. 4장 본문은 외부 위키(Aurora930 Pro)라 이 집계 밖이다.

## 3. 공식 저장소·URDF

저장소를 내려받아 파일을 직접 열어 확인했다.

| 사실 | 뜻 |
| --- | --- |
| 공개 브랜치는 `Jetson_Nano_ROS2` 하나 | Orin판 코드는 기기 이미지 안에만 있을 수 있음 |
| URDF 링크 47개, 구동 관절 29개 | 다리 18 + 팔 5 + 그리퍼 6(따라가는 5 포함) |
| `<gazebo>` 태그·센서·다리 `ros2_control`이 **하나도 없음** | 그대로 띄우면 모델만 보인다 |
| 공식 `ros2_control`은 팔 5축 + 그리퍼 1축 `mock_components`뿐 | 다리 18축은 직접 정의해야 함 |
| 메시 경로가 `package://`가 아니라 `file://` 절대경로 | MuJoCo는 못 읽는다 |
| 충돌 메시 = 시각 메시 (삼각형 158만) | 물리 계산이 무겁다 |
| 다리 관절 토크 상한 1 N·m로 적혀 있음 | HX-35HM 실제는 35 kg·cm ≈ 3.4 N·m |
| 보행 `kinematics.so` | aarch64 전용, Rust PyO3, GLIBC 2.17 요구 |
| 팔 `forward_kinematics.so` | **CPython 3.10** 빌드 |

### URDF 질량은 공시 무게와 그대로 비교할 수 없다

| 확인 | 값 |
| --- | --- |
| URDF 질량 합계 | 1.662 kg |
| 배터리 링크 | **없음** |
| 컨트롤러 링크 | **없음** |
| 다리 서보 18개 실제 무게 | 71 g × 18 = **1.278 kg** |
| URDF의 다리 전체 질량(구조 포함) | 0.424 kg — 서보 무게의 33% |

차이의 원인은 빠진 부품과 서보 질량 과소 모델링이다. 키트 등급 차이(수십 g)로는 설명되지 않는다.

## 4. 센서와 상태 추정 (공식 구성)

| 사실 | 값 |
| --- | --- |
| 라이다 | LDROBOT **LD19**, 드라이버 `ldlidar_stl_ros2`, 230400 baud |
| 라이다 해상도 | 초당 4,500점 ÷ 10 Hz = 한 바퀴 **450점(0.8°)** |
| 라이다 크롭 | 드라이버가 120~240°를 버린다 (`enable_angle_crop_func`) |
| 스캔 필터 | `laser_filters` 0.2~15 m, `/scan_raw` → `/scan` |
| IMU 경로 | `imu_raw` → `imu_calib` → `imu_corrected` → madgwick → `/imu` |
| IMU 발행 주기 | 컨트롤러 노드가 0.02초마다 = **50 Hz** |
| 상태 추정 | robot_localization EKF 30 Hz, 2D 모드 |
| EKF 입력 | rf2o의 vx·vyaw + IMU의 yaw·vyaw. **다리 오도메트리 없음** |
| SLAM | slam_toolbox `sync` 노드 |

## 5. 시뮬레이터에서 실제로 돌려 본 결과

공식 URDF 하나로 세 시뮬레이터를 올렸다. 과정과 실패 45건은
[SIMULATION.md](../guide/ko/SIMULATION.md)에 있다.

| | 걷기 | 센서 | 상태 추정 | SLAM | 실시간 계수 |
| --- | :---: | :---: | :---: | :---: | ---: |
| Gazebo (Harmonic) | O | O | O | O | 0.62 (창고 월드 0.91) |
| MuJoCo 3.13 | O | X | X | X | 1.00 |
| Isaac Sim 6.1 | O | X | X | X | 0.60 |

- 세 시뮬이 **같은 관절 29개**로 일치
- 보행은 공식 `kinematics.so`를 ARM64 컨테이너(qemu)에서 돌려 TCP로 사용.
  에뮬레이션에서도 초당 18,600회 — 필요량(50 Hz × 6다리)의 62배
- 전진 속도: Gazebo 18.6 mm/s, MuJoCo 175 mm/s, Isaac 180 mm/s.
  **같은 명령에 10배 차이**가 나며 원인은 접촉 처리 차이다 (공시 보행 속도 30~50 mm/s)
- 공식 IK 각도를 URDF 관절에 넣으면 발끝이 공식 좌표보다 **25 mm** 바깥에 떨어진다.
  부호는 (+1,+1,+1)이 맞다 (정기구학으로 8가지 조합 시험)

### 상태 추정 정확도 (Gazebo, 실기체 사양으로 맞춘 뒤)

25초 직진, Gazebo 실제 위치와 비교.

| | 이동 거리 | 오차 |
| --- | ---: | ---: |
| 실제 | 1.330 m | — |
| EKF `/odom` | 1.350 m | +1.5% |
| rf2o 원본 | 1.371 m | +3.1% |

공식 `laser_filters` 체인(0.2 m 미만 제거)을 붙이기 전에는 −29%였다.
자기 다리 반사를 걷어내는 것이 그 설정의 목적이었다.

### SLAM

창고 월드(`nav2_minimal_tb4_sim`)에서 24.6 × 24.4 m 지도(5 cm 격자), 점유 4,731칸.
앞 240°만 보므로 뒤쪽은 같은 자리를 다시 지나야 채워진다.

## 6. 배포판

| 사실 | 값 |
| --- | --- |
| 실기체 | Ubuntu **22.04.5** + ROS 2 **Humble** |
| 팔 기구학 바이너리 | CPython **3.10** (= 22.04) |
| 우리 시뮬 컨테이너 | Ubuntu 24.04 + Jazzy ([ADR-0005](decisions/ADR-0005-jazzy-dev-container.md)) |

24.04에서 실제로 부딪힌 차이:

| 증상 | 원인 |
| --- | --- |
| 팔 IK `.so`를 못 부름 | cp310 바이너리 ↔ 24.04는 Python 3.12 |
| `rf2o_laser_odometry` apt에 없음 | Jazzy 바이너리 미배포 (소스 빌드함) |
| `imu_calib` apt에 없음 | Jazzy 미배포 |
| 공식 SLAM 런치가 조용히 멈춤 | Jazzy의 slam_toolbox는 lifecycle 노드 |
| Gazebo 세대 차이 | Humble=Fortress ↔ Jazzy=Harmonic |
