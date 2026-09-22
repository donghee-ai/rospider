---
id: doc-references
title: 참고 자료
type: reference
status: active
updated: 2026-09-22
tags: [repos, papers]
related: [doc-simulation, doc-architecture, index-reference, ref-repositories, ref-official-wiki, ref-product-pages, ref-datasets]
---

# 07. 참고 자료

**출처 목록은 [reference/](../reference/)로 옮겼다.** 여기에는 설계에 참고한 코드·논문만 남긴다.

| 찾는 것 | 어디 |
| --- | --- |
| 공식 위키 주소·장 구성 | [reference/official-wiki](../reference/official-wiki.md) |
| 가격·사양 출처 | [reference/product-pages](../reference/product-pages.md) |
| 저장소와 참조 파일 | [reference/repositories](../reference/repositories.md) |
| 우리가 만든 산출물 | [reference/datasets](../reference/datasets.md) |

## 핵심

**[Hiwonder/ArmPi-Ultra](https://github.com/Hiwonder/ArmPi-Ultra)에 적층과
캘리브레이션 코드가 이미 있다.** ROSpider와 패키지 구조가 동일하므로
좌표계만 맞추면 이식된다. 젠가 베이스라인의 출발점.

```
armpi_ultra/
├── app/
│   ├── calibration.py      카메라·팔 캘리브레이션
│   ├── grasp.py            파지 제어
│   ├── tag_stackup.py      태그 기반 적층   ← 핵심
│   └── object_sorting.py   분류
├── driver/
│   ├── kinematics/         기구학
│   ├── controller/
│   └── servo_controller/
└── ...
```

## 공식

| 저장소 / 문서 | 쓰임 |
| --- | --- |
| [Hiwonder/ROSpider](https://github.com/Hiwonder/ROSpider) | 본체. `simulations/`, `driver/`, `example/`(pick and place 포함) |
| [Hiwonder/ArmPi-Ultra](https://github.com/Hiwonder/ArmPi-Ultra) | 적층·캘리브레이션·파지 이식 원본 |
| [ROSpider 문서 (Orin Nano)](https://docs.hiwonder.com/projects/ROSpider/en/jetson-orin-nano-version/) | 환경 설정과 튜토리얼 |
| [JetArm URDF 모델링·시뮬 문서](https://wiki.hiwonder.com/projects/JetArm/en/jetarm-orin-nano/docs/7.ROS1_Robot_Arm_URDF_Modeling_Simulation.html) | URDF와 MoveIt 설정 절차 |
| [제품 페이지](https://www.hiwonder.com/products/rospider) | 스펙 원본 |

## 커뮤니티

| 저장소 | 쓰임 |
| --- | --- |
| [connor-marsh/rospider_enigma](https://github.com/connor-marsh/rospider_enigma) | ROSpider 연구용 포크. `bringup_core.launch.py`로 필요한 노드만 기동, `sleep`/`wake` 서비스로 서보 전원 관리, `rospider_run` 래퍼. 커밋 145개로 가장 실전적 |
| [ENTECH-Industrial-Solution/hiwonder_ros2](https://github.com/ENTECH-Industrial-Solution/hiwonder_ros2) | ROSpider + Gazebo (Jazzy) 선례 |
| [luongdev-bot/ros2_ws](https://github.com/luongdev-bot/ros2_ws) | Hiwonder 공식 URDF → Gazebo Sim + MoveIt2 템플릿. `gz_ros2_control` 연결, 팔 처짐, mimic 그리퍼, TF 프레임 불일치 등 함정 정리 |
| [migsdigs/Hiwonder_xArm_ESP32](https://github.com/migsdigs/Hiwonder_xArm_ESP32) | 버스 서보 프로토콜 (각도 설정·읽기, 전압·온도 피드백) |

## 헥사포드 일반

IK를 직접 구현할 때 참고.

| 저장소 | 쓰임 |
| --- | --- |
| [humanifying9/hexapod-sim](https://github.com/humanifying9/hexapod-sim) | ROS2 Jazzy, 18관절 `ros2_control` effort 컨트롤러, tripod gait, coxa 경사 반영 IK |
| [KevinOchs/hexapod_ros](https://github.com/KevinOchs/hexapod_ros) | PhantomX 기반 ROS 헥사포드 스택, 2D·3D 매핑 |
| [HumaRobotics/phantomx_description](https://github.com/HumaRobotics/phantomx_description) | 헥사포드 URDF 레퍼런스, transmission과 Gazebo 플러그인 예시 |
| [jesimielcodes/hexapod_final_project](https://github.com/jesimielcodes/hexapod_final_project) | ROS2 + Gazebo Sim + `ros2_control` 모듈 구성 |

## 6축 팔 · 캘리브레이션

- **MoveIt Setup Assistant** — URDF에서 `moveit_config` 생성 (SRDF, 컨트롤러, 플래닝)
- [easy_handeye2](https://github.com/marcoesposito1988/easy_handeye2) — ROS2용 핸드아이 캘리브레이션.
  ROSpider는 카메라가 몸통 고정이므로 **eye-on-base**
- [handeye_calibration_ros2](https://github.com/shengyangzhuang/handeye_calibration_ros2) — RealSense + ArUco 기반 대안

## 파지 인식

젠가에는 과할 수 있으나 일반화 시 참고.

- [GraspNet-1Billion](https://www.codesota.com/robotics/grasping/graspnet-1billion) — 클러터 파지 검출 표준 벤치마크, 190장면 · 약 11억 파지 자세
- [AnyGrasp](https://arxiv.org/pdf/2212.08333) — 단일 시점 포인트클라우드 실시간 6-DoF 파지 검출

## 모바일 매니퓰레이션 문헌

| 논문 | 요지 |
| --- | --- |
| [Learning Multi-Stage Pick-and-Place with a Legged Mobile Manipulator](https://arxiv.org/abs/2509.03859) | 시뮬 학습만으로 실세계 80% 성공률. 탐색·접근·파지·운반·투하 |
| [Learning Dynamic Pick-and-Place for a Legged Manipulator](https://arxiv.org/html/2605.15713v1) | 저수준 보행 안정화 + 고수준 작업 실행 계층 구조 |
| [FT-WBC](https://arxiv.org/html/2606.24466) | 관절 고장 상황의 파지·배치 |

## 계획·검증 (VeriGraph 트랙, 보류)

- [VeriGraph 논문](https://arxiv.org/abs/2411.10446) — 씬그래프 기반 실행 검증.
  배포 파이프라인이 LangSAM으로 마스크를 얻고 AnyGrasp로 파지 자세를 예측하는 구조
- [VeriGraph 코드](https://github.com/daniekpo/verigraph) — ICRA 2026. 지각·파지 컴포넌트는 저작권 문제로 미포함
- [프로젝트 페이지](https://verigraph-agent.github.io/)

## 컴퓨팅

- [Orin Nano Super 개요](https://developer.nvidia.com/blog/nvidia-jetson-orin-nano-developer-kit-gets-a-super-boost/) — 67 TOPS, 102 GB/s, 8B급 모델 구동
- [Orin Nano LLM 벤치마크](https://ericxliu.me/posts/benchmarking-llms-on-jetson-orin-nano/) — 가용 VRAM과 메모리 대역폭 병목

## 상태추정 (향후 확장용)

현 플랫폼은 서보 토크 피드백이 없어 바로 적용되지 않는다. 참고만.

- [Contact-aided invariant EKF](https://journals.sagepub.com/doi/10.1177/0278364919894385) — InEKF 표준 참조. RHex 헥사포드 선례 포함
- [학습 기반 접촉 추정](https://arxiv.org/pdf/2106.15713) + [코드](https://github.com/UMich-CURLY/deep-contact-estimator)
- [FAST-LIO2 개요](https://www.emergentmind.com/topics/fast-lio2) — LiDAR-Inertial 오도메트리
