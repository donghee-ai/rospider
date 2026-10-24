---
id: index-facts
title: 3. 사실과 출처
type: index
status: active
updated: 2026-10-16
tags: [index, facts, sources]
related: [index-docs, index-root, index-follow, index-ours, index-notes, doc-facts, index-sources, ref-repositories, ref-official-wiki, ref-product-pages, ref-datasets, ref-roboseasy-convention, ref-hexapod-research, ref-sim-fidelity-nav, ref-sim2real-constants, ref-vla-rl-demo-survey, ref-openclaw-ch11-code, ref-hexapod-slam-papers, ref-rl-locomotion-papers, ref-rl-locomotion-repos, ref-rl-reward-design]
---

# 3. 사실과 출처

**확인한 것만 있는 곳.** 추측이나 계획은 [docs/4-메모/](../4-메모/)에 있다.

## 먼저 볼 것

| 문서 | 무엇 |
| --- | --- |
| [확인한사실](확인한사실.md) | **직접 열어 보고 돌려 본 것만.** 여기부터 읽으면 된다 |
| [프로젝트개요](프로젝트개요.md) | 이 프로젝트가 뭘 만드는가 |

## 조사 결과

| 문서 | 무엇 |
| --- | --- |
| [하드웨어](하드웨어.md) | ROSpider 사양, URDF 질량 문제 |
| [실행환경](실행환경.md) | 모델을 돌리는 호스트·컨테이너·시뮬레이터 판 (Humble + Fortress 주, Isaac 6.1 둘째, MuJoCo 보류) |
| [키트비교](키트비교.md) | 등급 4종 가격·구성 차이 |
| [컨트롤러비교](컨트롤러비교.md) | 컨트롤러 5종, 보유 장비 활용안 |
| [교재분석](교재분석.md) | 공식 교재 11장 73절 분량 집계 |

## 출처

수치를 쓸 때는 **여기 있는 출처를 달고**, 없으면 "미확인"이라고 적는다.

| 문서 | 무엇 |
| --- | --- |
| [출처-README](출처-README.md) | 출처 정리 규칙 |
| [출처-official-wiki](출처-official-wiki.md) | 공식 위키 (번역·재현의 기준) |
| [출처-product-pages](출처-product-pages.md) | 상품·부품 페이지 (가격·사양) |
| [출처-repositories](출처-repositories.md) | 저장소와 참조 파일 |
| [출처-datasets](출처-datasets.md) | 우리가 만든 산출물 |
| [출처-roboseasy-컨벤션](출처-roboseasy-컨벤션.md) | 팀 코드 컨벤션 (git·Python·ROS2) |
| [출처-6족리서치](출처-6족리서치.md) | 서보·카메라 사양 정정, 시연 저장소, 6족 강화학습 (2026-09-24) |
| [리서치-시뮬충실도와자율주행](리서치-시뮬충실도와자율주행.md) | 시뮬이 쉬운/어려운 곳, sim-to-real 모델링, 밀기 역학, 자율주행 실패 원인과 우선순위 (2026-09-25) |
| [리서치-simtoreal실무와상수](리서치-simtoreal실무와상수.md) | 실무자들의 sim-to-real 절차와 현실에 가까운 상수 (서보·무작위화·마찰·센서 노이즈), 우리 시뮬 교정표 (2026-09-25) |
| [리서치-VLA와RL과시연](리서치-VLA와RL과시연.md) | VLA 후보 VRAM·가중치, 6족 RL 저장소·학습 시간, 의미 탐색 패키지, 공식 위키 11장 체화 AI 절 (2026-10-13) |
| [리서치-RL보행문헌](리서치-RL보행문헌.md) | 다리 로봇 RL 보행 문헌 — 험지(Lee·Rudin·RMA), 계단(Siekmann·Qu SpiderPi 18 cm), 육족(Azayev·CPG·모방 사전), 저가 서보 sim-to-real(Mini Pupper 76 ms·BAM), 설계 함의 (2026-10-24) |
| [리서치-RL보행저장소](리서치-RL보행저장소.md) | RL 보행 저장소·프레임워크 — Isaac Lab 3.0(버전 짝·Newton 백엔드·지형·액추에이터), legged_gym, mjlab, MuJoCo Playground, 육족·Spot 저장소, 권고와 리스크 (2026-10-24) |
| [리서치-RL보상설계](리서치-RL보상설계.md) | RL 보상 설계 — legged_gym·Isaac Lab(Go2·Spot·H1)·unitree_rl_lab·walk-these-ways 가중치 표, 계단·6족 전용 항, alive 대 전진(Reda·Hwangbo), 계단 평가 규약, ROSpider 권장 보상표 (2026-10-24) |
| [리서치-6족로봇SLAM논문](리서치-6족로봇SLAM논문.md) | 6족·다리 로봇의 LiDAR-SLAM·상태추정(Leg-KILO·VILENS·Pronto)·스캔 왜곡 보정·2D SLAM 비교·몸 수평 유지·오픈소스 6족 ROS 2 프로젝트, 실험-0026과의 접점 (2026-10-16) |
| [리서치-OpenClaw와공식11장코드](리서치-OpenClaw와공식11장코드.md) | 공식 11장 코드가 비공개 `speech`에 막힌 것과 대역으로 넘는 법, OpenClaw 본체·Hiwonder 스킬·설치·위험, rosclaw (2026-10-13) |

## 상위

[../README.md](../README.md)
