---
id: index-rl
title: rl/ — 강화학습 보행 (Isaac Lab)
type: index
status: active
updated: 2026-10-24
tags: [rl, locomotion, isaac, workspace]
related: [index-root, adr-0014, exp-0028, pkg-policy]
---

# rl/ — 강화학습 보행

ROSpider 18자유도(팔 고정) 다리 정책을 Isaac Lab 3.0 + rsl_rl(PPO)로 학습한다. ROS 패키지가
아니다 — Isaac 컨테이너의 Python 3.12 venv에서 돈다. 배포(ONNX → 공식 서보 토픽)는
`ws_official/src/rospider_policy`가 맡는다.

| 무엇 | 어디 |
| --- | --- |
| 왜·무엇을 근거로 | [결정기록 ADR-0014](../결정기록/ADR-0014-rl-locomotion.md), [실험-0028](../docs/2-우리가한것/실험-0028-강화학습보행.md) |
| 컨테이너 | `docker/Dockerfile.isaac-rl`, `./docker/run.sh isaac-rl-build` → `isaac-rl` |
| 로봇 입력 | `ws/build/sim51/rospider_armfixed.urdf` (`make_sim_urdf --arm-fixed`, ws_official을 source한 채) |
| 코드 | `rospider_rl/` — 아래 구조 |

```
rl/
├── README.md
├── rospider_rl/              Python 패키지 (Isaac Lab 확장)
│   ├── __init__.py           gym 태스크 등록 (Rospider-Rough-v0 …)
│   ├── robot.py              ROSpider 관절 모델: URDF→USD, 서보 구동기(지연 PD, 토크·속도 한계), 선 자세
│   ├── terrain.py            지형 교육과정: 평지 → 울퉁불퉁 → 단·계단 (높이는 다리 길이 비율)
│   ├── env_cfg.py            관측·행동·보상·종료·무작위화 (ManagerBased)
│   ├── agent_cfg.py          rsl_rl PPO 설정
│   └── export.py             학습된 정책 → ONNX (+ 관측 정규화 상수)
├── scripts/
│   ├── train.py              학습
│   ├── play.py               재생·영상·지표
│   └── eval_terrain.py       실험-0010과 같은 시험장 채점 (단·계단·경사)
└── runs/                     결과 — git 밖
```
