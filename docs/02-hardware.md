---
id: doc-hardware
title: 하드웨어
type: design
status: active
updated: 2026-09-22
tags: [rospider, jetson, servo]
related: [doc-overview, doc-architecture, doc-simulation, doc-kit-comparison, doc-controller-comparison]
---

# 02. 하드웨어

플랫폼은 [Hiwonder ROSpider](https://www.hiwonder.com/products/rospider). 자체 제작이 아닌
기성 교육용 키트라 하드웨어 리스크는 낮고, URDF와 Gazebo 시뮬도 공식 제공된다.

## 사양

| 항목 | 사양 |
| --- | --- |
| 몸체 자유도 | 18DOF (6다리 × 3관절) + 카메라 팬 관절 |
| 팔 | 6DOF (그리퍼 포함) |
| 서보 | 다리 18축 HX-35HM (개당 71g, 35kg·cm), 팔 HTS-20H (개당 58g) 계열 |
| 무게 | 3.2kg (상품 페이지 "Product weight 3.2 KG (Ultimate Kit)" — 조립 완제품 기준) |
| 서브컨트롤러 | STM32F407VET6 |
| 뎁스카메라 | Aurora930 Pro (구조광) |
| LiDAR | STL-19P D500 (2D TOF) |
| 마이크 | WonderEcho Pro, 6마이크 어레이 |
| 배터리 | 11.1V 6000mAh, 약 60분 |
| OS | Ubuntu 22.04.5 + ROS2 Humble |
| 저장장치 | 128GB SSD (Orin 계열) |
| 알고리즘 스택 | YOLO26, OpenCV, MoveIt2, MediaPipe |

### URDF 질량과 공시 무게는 그대로 비교할 수 없다

공식 URDF의 질량 합계는 **1.662 kg**이고 공시는 3.2 kg이다. 이 차이를 "URDF가 52%"라고
말하면 오해다. 링크 47개를 열어 보고 확인한 사실은 이렇다.

| 확인 | 값 |
| --- | --- |
| **배터리 링크** | **없음** |
| **컨트롤러(Jetson) 링크** | **없음** |
| 다리 서보 18개 실제 무게 | HX-35HM 71g × 18 = **1.278 kg** |
| URDF의 다리 전체 질량 (구조 포함, 18축) | 0.424 kg — 서보 무게의 **33%** |
| 카메라·라이다·IMU 링크 | 있음 (15.4g / 38.6g / 9.0g) |

즉 차이의 주된 원인은 **빠진 부품(배터리·컨트롤러)과 서보 질량의 과소 모델링**이다.
키트 등급(카메라·마이크) 차이는 수십 g 수준이라 설명이 되지 않는다.

배터리·컨트롤러의 실제 무게는 **미확인**이다. 실기체가 오면 부품별로 달아 본다.

## 컨트롤러

**미확정** ([adr-0004](decisions/ADR-0004-education-materials-pivot.md)). 후보 비교와 권고는
[11-controller-comparison](11-controller-comparison.md). 명기팀은 Orin Nano Developer Kit 2대를 보유하고 있다.

초기에 "젯슨 나노 8GB"로 전달됐으나 그런 조합은 존재하지 않는다. Jetson Nano는
2GB/4GB만 출시됐고, 제품 페이지의 8GB 옵션은 Orin Nano Super 또는 Orin NX다.
아래 표는 초기 검토 당시의 비교다.

| 항목 | Jetson Nano 4GB | Orin Nano Super 8GB |
| --- | --- | --- |
| GPU | Maxwell 128코어 | Ampere 1024코어 + 32 텐서코어 |
| 연산 | 약 0.47 TFLOPS | 67 TOPS (INT8) |
| 메모리 대역폭 | 25.6 GB/s | 102 GB/s |
| 가용 VRAM | 약 2GB | 약 5.2GB (OS 점유 후) |
| 온디바이스 모델 | 경량 CNN | 8B급 LLM·VLM·ViT 가능 |

### 영향

- 인식 파이프라인 전체를 온보드에서 돌릴 수 있다. YOLO 검출, 파지 자세 추정,
  깊이 처리 모두 여유 있음
- 소형 VLA 실험이 가능한 사양. 다만 이번 범위에서는 후순위
- 단일 스트림 LLM 추론은 메모리 대역폭이 병목이라 3B~8B 양자화 모델이
  초당 십수 토큰. 대화형 상위 판단은 외부 API가 맞다
- **참조 문서와 브랜치가 다르다.** `Jetson_Nano_ROS2` 브랜치가 아니라
  Orin 계열 문서를 봐야 한다. JetPack 6.x

## 제약

### 버스 서보는 위치 제어만 된다

토크 제어나 임피던스 제어가 불가능하다. 힘 기반 파지 전략을 쓸 수 없고,
놓는 순간의 미세 충격을 흡수할 방법이 없다. 동급 Hiwonder 버스 서보의
공시 정밀도는 0.2도 수준.

**피드백은 위치·전압·온도만 나온다.** 전류나 토크는 제공하지 않는다.
따라서 운동량 관측기 기반 접촉 추정은 이 플랫폼에서 불가능하다.

### IK 라이브러리가 비공개

제품 리뷰에서 지적됐고 Hiwonder도 하위 IK 라이브러리는 오픈소스가 아니라고
답변했다. 공개된 것은 모션 제어와 기구학 API·예제 수준.

→ **URDF 기반으로 팔 IK를 직접 구현해야 한다.**

다만 **다리 보행 IK(`kinematics.so`)는 빌려 쓸 수 있다.** aarch64 전용 바이너리지만
qemu 에뮬레이션으로 x86 PC에서도 호출된다 (실측 초당 18,600회). 시뮬 보행은 이 방식으로
공식 IK를 그대로 쓴다 — [guide/ko/SIMULATION.md](../guide/ko/SIMULATION.md) 5절.
공식 IK의 링크 길이 모델은 URDF 치수와 25mm 어긋난다.

### 기타

- 2D LiDAR라 3D 장애물 인식은 뎁스카메라에 의존
- 기본 systemd가 부팅 시 전체 노드를 띄워 서보가 계속 켜진 채 배터리를 소모한다.
  `connor-marsh/rospider_enigma` 포크의 `sleep`/`wake` 서비스 방식을 참고할 것
- 구조광 뎁스카메라는 겹치거나 얇은 물체의 경계 추출이 약하다.
  블록을 겹치지 않게 배치하는 이유

## 확인 필요

- 구매할 Kit 등급 — 등급별 구성 차이는 [10-kit-comparison](10-kit-comparison.md)
- 팔 페이로드와 리치 실측
- 그리퍼 조 두께와 최대 개구폭 — 젠가 블록 사이 간격 설계에 직결
- 카메라 장착 위치와 팔 작업 영역의 겹침
