---
id: adr-0005
title: 개발 컨테이너를 ROS 2 Jazzy(Ubuntu 24.04)로
type: decision
status: active
updated: 2026-09-20
tags: [docker, ros2, simulation]
related: [index-decisions, guide-simulation-ko, guide-simulation-en, doc-simulation, doc-controller-comparison]
---

# ADR-0005. 개발 컨테이너를 ROS 2 Jazzy(Ubuntu 24.04)로

- 상태: 채택
- 날짜: 2026-09-20

## 맥락

시뮬레이션을 PC에서 올리기로 했고, **다른 사람도 같은 환경에서 재현**하는 것이 목적이라
호스트 직접 설치가 아니라 도커로 간다. 기존 `docker/Dockerfile`은 ROS 2 Humble(Ubuntu 22.04)
기준이었다. 실기체와 공식 VM은 Humble이다.

## 결정

개발 컨테이너를 **ROS 2 Jazzy + Ubuntu 24.04 + Gazebo Harmonic**으로 옮긴다.
실기체와 위키 10장 재현은 이 컨테이너가 아니라 공식 VM으로 한다.

## 근거

- 팀 PC가 Ubuntu 24.04다. 호스트와 컨테이너 배포판이 같으면 GPU·X11 문제를 덜 겪는다
- 공개된 유일한 ROSpider Gazebo 선례(ENTECH)가 24.04 + Jazzy + Harmonic 조합이다.
  막혔을 때 대조할 대상이 있다
- 필요한 패키지가 Jazzy에 전부 있다. 공식 MoveIt 설정이 요구하는
  `trac_ik_kinematics_plugin`까지 확인했다
- Humble은 2027년 5월에 지원이 끝난다. 교육자료의 수명을 생각하면 새 LTS가 낫다

## 결과

**포기하는 것**

- 실기체(Humble)와 배포판이 다르다. 실기체 코드를 이 컨테이너에서 그대로 빌드하는 것은
  보장되지 않는다. 우리가 쓰는 것은 `rospider_description`과 `robot_moveit_config` 두 개뿐이라
  지금은 문제가 없다
- 공식 위키 10장을 이 컨테이너로 재현할 수 없다. 10장은 VM 전용 절차다

**감수하는 것**

- 24.04는 PEP 668이 적용돼 `pip3 install`이 그냥은 안 된다. Dockerfile에
  `--break-system-packages`가 필요하고, 가능한 것은 apt로 설치한다
- 24.04에서 없어지거나 이름이 바뀐 패키지가 있다(`libgl1-mesa-glx` 등).
  겪은 것은 [SIMULATION 가이드](../../guide/ko/SIMULATION.md)의 "막힌 곳" 표에 모은다

## 참고

컨테이너 구성은 [docker/README.md](../../docker/README.md).
컨트롤러 선택과는 별개 결정이다 ([11-controller-comparison](../11-controller-comparison.md)).
