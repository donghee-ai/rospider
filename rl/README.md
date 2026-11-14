---
id: index-rl
title: rl/ — 강화학습 보행 (Isaac Lab)
type: index
status: active
updated: 2026-11-14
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
| 돌리기 | `./rl/train.sh usd` (URDF → USD, 처음 한 번) → `calib`(사전 보행 부호·연기 시험) → `train --task Rospider-Rough-v0 --num_envs 4096 physics=isaacsim_physx` → `export --task … --checkpoint … --out runs/export/rough` → 채점 `scripts/eval_terrain.py`(지형별)·`scripts/eval_step.py`(높이별 단), 진단 `scripts/diag_env.py`. 이어 학습은 `train --task Rospider-Step-v0 --checkpoint <model.pt>` |
| 결과 | `runs/logs/rsl_rl/<experiment>/<run>/`(체크포인트·TensorBoard), `runs/export/<name>/policy.onnx` + `policy_meta.json` — git 밖. 보관본: GitHub Release [`weights-2026-11-14`](https://github.com/donghee-ai/rospider/releases/tag/weights-2026-11-14) (r45·r46·r47·r49 ONNX + 마지막 체크포인트, export 전체 39개) |

```
rl/
├── README.md
├── rospider_rl/              Python 패키지 (Isaac Lab 확장)
│   ├── __init__.py           gym 태스크 등록 (Rospider-Rough/Step/Stairs10/Stairs16-v0 …)
│   ├── env.py                보상 합을 0 아래로 자르는 환경 (legged_gym only_positive_rewards)
│   ├── robot.py              ROSpider 관절 모델: RL용 URDF·USD, 서보 구동기(지연 PD, 토크·속도 한계), 선 자세
│   ├── gait.py · gait_params.py  삼각보행 사전 (torch) · 그 상수 (배포 노드와 공유)
│   ├── terrain.py            지형 교육과정: 평지 → 울퉁불퉁 → 단·계단 (높이는 다리 길이 비율)
│   ├── terrain_mixed.py      단마다 높이가 다른 피라미드 계단(참 포함) — 균일 계단 과적합 방지
│   ├── mdp.py                잔차 보행 행동, 위상 관측, 삼각 접지·서보 속도 벌점, 지형 기준 높이 끝냄, 작은 로봇용 교육과정
│   ├── env_cfg.py            관측·행동·보상·종료·무작위화 (ManagerBased)
│   ├── agent_cfg.py          rsl_rl PPO 설정
│   └── scan_params.py        앞 높이 지도(actor 관측) 상수 — torch 없음 (ADR-0016)
├── scripts/
│   ├── train.py · play.py    학습 · 재생(Isaac Lab 통합 CLI + 우리 태스크 등록)
│   ├── export.py             학습된 정책 → ONNX + policy_meta.json (torch 대비 검증)
│   ├── eval_terrain.py       지형 종류 × 난이도 채점 (전진 거리·넘어짐; --heading)
│   ├── eval_step.py          높이별 단 오르기 (도움닫기/정지 출발, 네 단 연속, 벽 비빔 시간)
│   ├── record_step.py        단 오르기 영상 (장면 카메라 센서, 로봇 따라가기)
│   ├── record_house.py       집 안 끝에서 끝(거실 → 복도 → 계단) 영상 — 집 USD는 make_house.py --usd
│   ├── widen_checkpoint.py   체크포인트 따뜻한 출발 변환 (행동 폭 배율·관측 열 끼우기)
│   ├── plot_curves.py        학습 곡선 그림
│   ├── calib_gait.py         사전 보행 부호 보정 + 연기 시험
│   └── diag_env.py           리셋 뒤 1 s 진단 (높이·접촉·토크 포화·끝남 사유)
└── runs/                     결과 — git 밖
```
