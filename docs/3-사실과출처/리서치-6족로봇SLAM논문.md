---
id: ref-hexapod-slam-papers
title: 6족·다리 로봇의 SLAM·LiDAR·상태추정 논문 모음 (2026-10-16)
type: reference
status: active
updated: 2026-10-16
tags: [research, slam, lidar, hexapod, legged, odometry, state-estimation]
related: [index-facts, exp-0026, ref-hexapod-research, ref-vla-rl-demo-survey]
---

# 6족·다리 로봇의 SLAM·LiDAR·상태추정 논문 모음

사용자 요청(10-16 새벽 "슬램·라이다 논문, 6족·거미 로봇 정보를 모아봐")으로 웹에서 찾은 것. **초록·검색 요약 수준으로만 확인했고 본문은 읽지 않았다** — 수치를 인용할 때는 원문을 열어 볼 것.
우리 상황(실험-0026: 공식 보행으로 60~75 %, 궤적 직접 재생 보행으로 99 %)과 맞닿는 지점을 7절에 적었다.

## 1. 6족 로봇 + LiDAR-SLAM을 직접 다룬 것

| 논문 | 무엇 | 우리와의 접점 |
| --- | --- | --- |
| Seki, Yamamoto, Nagasawa, "The Influence of Micro-Hexapod Walking-Induced Pose Changes on LiDAR-SLAM Mapping Performance", *Sensors* 2024, 24(2):639 — [MDPI](https://www.mdpi.com/1424-8220/24/2/639), [PMC](https://www.ncbi.nlm.nih.gov/pmc/articles/PMC10820142/) | 소형 6족과 크롤러에 같은 LiDAR·SLAM을 얹어 비교. 6족은 걸으며 몸 축(롤·피치)이 바뀌어 점군이 흔들리고 지도 정확도가 떨어진다. IMU로 몸 축 변화를 보정하는 것을 후속으로 제안 | **우리 결론과 같은 방향**: 발끝 잘림(0.7° 숙임)을 고치자 앞 절반 지도가 99 %가 됐고, 보행 실행 경로(서보 뒤따름)가 남은 차이를 만든다 |
| "Autonomous navigation system for hexa-legged search and rescue robot using LiDAR" — [ResearchGate](https://www.researchgate.net/publication/378647754_Autonomous_navigation_system_for_hexa-legged_search_and_rescue_robot_using_LiDAR) | ROS hector_SLAM으로 6족 지도·항법, 시뮬에서 바위·균열·경사 지형. 지도 오차 약 0.21 %(일반)·5.34 %(원형 길) | hector는 루프 닫힘이 없고 급회전에 약하다(4절) — 우리 Cartographer 선택과 견줄 근거 |
| "Hexapod robot for enhancing emergency response in disaster scenarios", *SN Applied Sciences* 2026 — [Springer](https://link.springer.com/article/10.1007/s42452-026-08418-2) | 360° LiDAR + 열화상 + 가스 센서, ICP 점군 정합으로 3D 지도 | 3D LiDAR 쪽. 우리는 2D |
| "Spider Inspired Hexapod Mobile Robot with Ultrasonic SLAM Exploration in Hazardous Environment" — [ResearchGate](https://www.researchgate.net/publication/387297911_Spider_Inspired_Hexapod_Mobile_Robot_with_Ultrasonic_SLAM_Exploration_in_Hazardous_Environment) | 2D LiDAR SLAM + 랜드마크 위치 추정 (ROS·RViz), 초음파 병용 | 참고만 |
| Schmidt, Kasiński, "The Visual SLAM System for a Hexapod Robot", ICCVG 2010 — [Springer](https://link.springer.com/chapter/10.1007/978-3-642-15907-7_32) | 카메라 기반 (LiDAR 아님) | 옛 참고 |

## 2. 다리 로봇 상태추정·오도메트리 (LiDAR·IMU·다리 기구학 융합)

| 논문 | 핵심 | 우리와의 접점 |
| --- | --- | --- |
| Ou, Li, Li, **Leg-KILO: Robust Kinematic-Inertial-Lidar Odometry for Dynamic Legged Robots**, IEEE RA-L 2024 — [IEEE](https://ieeexplore.ieee.org/document/10631676/), [GitHub](https://github.com/ouguangjun/Leg-KILO) | 다리 오도메트리(접지 높이 제약을 넣은 오차상태 칼만 필터) + LiDAR 오도메트리 + 루프 닫힘을 그래프 최적화로 묶음. trot 보행의 발 충격이 IMU를 망치고 LiDAR 스캔을 뒤트는 문제에 **스캔을 잘게 잘라 다시 잇는(adaptive scan slicing/splicing)** 방법 | 우리 다리 오도메트리 + Cartographer의 다음 단계 후보. "발 충격 → 스캔 왜곡"이 바로 우리 서보 경로 문제의 이름 |
| Wisth, Camurri, Fallon, **VILENS**, IEEE T-RO 2022 — [arXiv](https://arxiv.org/pdf/2107.07243) | 시각·관성·LiDAR·다리 넷을 팩터 그래프로 긴밀 융합. 다리 오도메트리 드리프트를 **선형 속도 편향 항**을 상태에 넣어 온라인 추정 | 우리 다리 오도메트리 배율(0.91→1.0, 보행마다 다름)을 상수가 아니라 온라인 편향으로 두는 방식의 근거 |
| Camurri 외, **Pronto**, Frontiers in Robotics and AI 2020 — [PDF](https://www.robots.ox.ac.uk/~mobile/drs/Papers/2020FRONTIERS_camurri.pdf) | IMU + 다리 오도메트리 EKF, 시각·LiDAR 보정 입력. 오픈소스 ROS | 구조가 우리 EKF(다리 + 자이로)와 같다 |
| Blösch 외, "State estimation for legged robots — consistent fusion of leg kinematics and IMU", RSS 2013 | 다리 기구학 + IMU 융합의 기초 | 교과서 참고 |
| "Tightly-Coupled LiDAR-IMU-Leg Odometry with Online Learned Leg Kinematics Incorporating Foot Tactile Information", 2025 — [arXiv](https://arxiv.org/pdf/2506.09548) | 발 촉각 정보로 다리 기구학을 온라인 학습 | 실물에 발 센서가 없어 참고만 |
| Lin, Komsuoglu (Penn), "Toward a 6 DOF Body State Estimator for a Hexapod Robot with Dynamical Gaits" — [Penn](https://repository.upenn.edu/ese_papers/132) | RHex(6족)에서 자이로 + 다리 변형 기반 몸 자세 추정 | 6족 전용 상태추정의 드문 예 |
| Gupta (CMU 석사), "State Estimation for Legged Robots using Proprioceptive Sensors" — [CMU RI](https://www.ri.cmu.edu/publications/state-estimation-for-legged-robots-using-proprioceptive-sensors) | 발 접지 정보로 IMU·엔코더를 보정하는 EKF, 실물 6족에서 시험, 다리 수·보행에 무관 | 우리 다리 오도메트리의 디딤 판정(높이 띠)과 같은 발상 |
| Chilian 외 (DLR Crawler) | 정보 필터로 IMU + 시각 + 다리 오도메트리, **발 셋 이상 접지일 때만** 다리 갱신 | 삼각보행은 늘 셋이 디디므로 우리에 맞음 |
| Yang 외 (CMU), COCLO "Contact-Centric Leg Odometry" | 접지 상태 중심의 SR-UKF, 평지·경사·계단에서 VINS와 비교 | 접지 판정의 다른 길 |

## 3. 스캔 왜곡(모션) 보정

| 출처 | 핵심 | 접점 |
| --- | --- | --- |
| "Piecewise Linear De-skewing for LiDAR Inertial Odometry" — [arXiv](https://arxiv.org/pdf/2108.06078); FAST-LIO2 방식 설명 — [Ouster 문서](https://docs.ouster.com/sdk-docs/features/mapping/motion-compensation.html) | 점마다 시각으로 자세를 보간해 한 시각으로 옮긴다(IMU 적분) | 2D LD19(10 Hz, 한 바퀴 100 ms) 안에서 몸이 움직이면 같은 왜곡이 생긴다. Cartographer 2D는 점 시각을 쓰지 않는다 |
| Vizzo 외, **KISS-ICP** — [arXiv](https://arxiv.org/pdf/2209.15397) | 등속 모델·바퀴 오도메트리·IMU 셋 중 하나를 사전 자세로 쓰는 단순 ICP | "등속 가정만으로도 된다"는 기준선 |
| "2D 단면 스캔의 왜곡을 거리 측정만으로 속도 추정해 보정" — [arXiv 2303.07312](https://arxiv.org/abs/2303.07312v3) | 저주파 2D 스캐너용, IMU·오도메트리 없이 | 우리 2D 10 Hz에 바로 해당하는 드문 2D 논문 |
| Leg-KILO (2절) | 스캔을 잘라 다시 잇는 방식이 보행 충격 왜곡 대응 | 위와 같음 |

## 4. 2D SLAM 알고리즘 비교 (바퀴·시뮬 기준 — 다리 로봇 직접 비교는 못 찾음)

| 출처 | 결과 |
| --- | --- |
| "Mapping performance comparison of 2D SLAM algorithms based on different sensor combinations", J. Phys.: Conf. Ser. 2021 — [IOP](https://iopscience.iop.org/article/10.1088/1742-6596/2024/1/012056/pdf) | Cartographer가 지도 오차 가장 낮음 > Gmapping, Hector |
| "Performance evaluation of 2D LiDAR SLAM algorithms in simulated orchard environments", Comput. Electron. Agric. 2024 — [ScienceDirect](https://www.sciencedirect.com/science/article/abs/pii/S0168169924003855) | Cartographer 정확도 최고, Hector 연산 최소 |
| "2D SLAM Algorithms Characterization, Calibration, and Comparison …", *Sensors* 2022 — [MDPI](https://www.mdpi.com/1424-8220/22/18/6903) | 자세 오차·지도 정확도·CPU·메모리 종합 비교 |
| "Comparison of Various SLAM Systems for Mobile Robot in an Indoor Environment" — [arXiv](https://arxiv.org/pdf/2501.09490) | Hector는 루프 닫힘 없음, 급회전에 약함; Gmapping은 거친 지형에 가장 취약 |

→ 우리 선택(Cartographer, 공식 slam_toolbox 12~18 % 대 Cartographer 60~99 %)과 같은 방향. 단 모두 바퀴·시뮬이라 다리 로봇의 흔들림은 안 다뤘다.

## 5. 걷는 중 몸 수평 유지 (IMU 자세 안정화)

| 출처 | 핵심 |
| --- | --- |
| "Analysis of Stabilization Control in a Hexapod Robot: An Approach Utilizing MPU6050 and Kalman Filtering", Springer 2025 — [Springer](https://link.springer.com/chapter/10.1007/978-3-031-98290-3_9) | Freenove 6족, IMU + 칼만 + PD로 걷는 중 롤·피치 보정 |
| "Body levelling of a hexapod robot using the concept of sensor fusion" — [ResearchGate](https://www.researchgate.net/publication/321353451_Body_levelling_of_a_hexapod_robot_using_the_concept_of_sensor_fusion) | 센서 융합 기반 몸 수평 |
| "Development and implementation of a new approach for posture control of a hexapod robot to walk in irregular terrains" — [ResearchGate](https://www.researchgate.net/publication/376866772_Development_and_implementation_of_a_new_approach_for_posture_control_of_a_hexapod_robot_to_walk_in_irregular_terrains) | IMU 기울기 + 퍼지 + IK로 경사에서 몸 안정 |
| "SPINDER: an open-source 18-DoF hexapod robot with hierarchical CPG control and analytic inverse kinematics", *Sci. Rep.* 2026 — [Nature](https://www.nature.com/articles/s41598-026-56856-0) | 오픈소스 18축 6족(우리와 같은 축 수), CPG 보행 + 해석적 IK |
| Bézier 발끝 궤적이 복합 사이클로이드보다 몸 자세 요동을 줄였다는 보고(검색 요약) | 궤적 모양이 몸 흔들림에 영향 |

→ 공식 스택엔 걷는 중 IMU 수평 보정이 없다(평지). 공식 API `pose_transform_euler`로 덧씌우기 노드가 할 수 있는 자리이나, 지금은 발끝 구 뒤 흔들림이 σ 0.07°라 우선순위가 낮다(ADR-0009와 같은 판단).

## 6. 오픈소스 6족 ROS 2 프로젝트 (코드·설정 참고)

| 저장소 | 내용 |
| --- | --- |
| [Deepakk-06/hexapod-6](https://github.com/Deepakk-06/hexapod-6) | Jetson Orin Nano + STS3215 서보 18개, 자체 IK·삼각/물결 보행, RPLidar A1, SLAM·Nav2. **속도 연속 발끝 궤적(smootherstep)으로 충격·저크 감소** |
| [MinaNan1/hexapod-ros2](https://github.com/MinaNan1/hexapod-ros2) | Humble, RTAB-Map LiDAR SLAM, A*, 프런티어 탐색, 웹 제어 |
| [Kaneki11-re/Hexapod](https://github.com/Kaneki11-re/Hexapod) | Jazzy 디지털 트윈: Gazebo·ros2_control·LiDAR·IMU·EKF·slam_toolbox (보행·Nav2는 아직) |
| [ariegweomamerie/hexapod_ros2](https://github.com/ariegweomamerie/hexapod_ros2) | Jazzy·Gazebo, 삼각보행 IK, ros2_control, /cmd_vel |
| [Hiwonder Hackster: Bio-Mimetic Hexapod Navigation](https://www.hackster.io/HiwonderRobot/bio-mimetic-hexapod-navigation-fusing-tof-lidar-with-18-dof-7dc5cd), [ROSpider 제품 페이지](https://www.hiwonder.com/products/rospider) | 제조사 글: IMU로 경사 감지 → 다리 길이 조절로 몸 수평 |
| [Hackster Spider bot](https://www.hackster.io/team-big-b/spider-bot-ddf11d) | Nav2 속도 명령을 학습 보행 정책에 넣음. 정적 불안정 75 % — 보행이 지도·항법을 좌우한다는 사례 |
| CTU-CRAS-NORLAB, DARPA SubT — [arXiv](https://arxiv.org/pdf/2110.05911) | 지하 다중 로봇 탐색 시스템(6족 포함) |

## 7. 우리에게 주는 함의 (실험-0026과 맞대어)

1. **"걸으며 생기는 몸 자세 변화가 2D LiDAR 지도를 망친다"**는 6족 전용 논문(1절 Seki 2024)이 있고, 우리 측정(발끝 잘림 0.7° → 지도 두 겹, 고친 뒤 99 %)과 일치한다. 발표의 "시뮬 결함 발견" 절에 이 논문을 근거로 붙일 수 있다.
2. 공식 보행(서보 경로)에서 남은 25점은 **발 충격·서보 뒤따름이 만드는 스캔 왜곡**이고, 그 대응이 Leg-KILO의 스캔 자르기·잇기와 2D 전용 왜곡 보정(2303.07312)이다. Cartographer 2D는 점 시각을 안 쓰므로, 적용하려면 LD19 스캔을 다리 오도메트리로 점마다 보정하는 전처리 노드(우리 쪽)가 필요하다 — 실물에서 할 만한 다음 과제.
3. 다리 오도메트리 배율은 보행마다 달랐다(0.91, 1.0, traveling에서 더 큼). VILENS처럼 **속도 편향을 온라인 추정**하는 쪽이 맞다.
4. 2D SLAM 비교 논문들은 모두 Cartographer를 최고로 꼽지만 다리 로봇은 안 다뤘다. 우리 공정 비교(실험-0025·0026)가 그 빈자리를 메우는 자료다.
5. 오픈소스 6족들은 대부분 **자체 IK·궤적 보행 + slam_toolbox/RTAB-Map**이다. 우리 "시뮬용 보행 모드"가 바로 그 구조이고, 공식 보행과의 차이를 수치로 보인 것이 우리 기여다.

## 한계

- 검색 요약·초록만 봤다. 본문 수치는 인용 전에 확인한다.
- 6족 + 2D LiDAR + Cartographer를 정량 비교한 논문은 못 찾았다(다리 로봇 LiDAR-SLAM은 대부분 4족·3D LiDAR).
