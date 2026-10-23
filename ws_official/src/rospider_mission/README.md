---
id: pkg-mission
title: rospider_mission
type: package
status: draft
updated: 2026-10-15
tags: [ros2, package, mission, scenario, openclaw]
related: [index-official, pkg-openclaw, pkg-sim-overlay, doc-midterm-plan, exp-0026]
---

# rospider_mission

시나리오(임무)를 **단계 객체**로 정의하고 ROS 2 노드 `mission_director`가 실행한다. 자동으로 끝까지 돌리거나,
OpenClaw 에이전트와의 대화("다음 단계 진행해")로 한 단계씩 간다. 로봇 쪽은 공식 스택 + [rospider_openclaw](../rospider_openclaw/README.md)
연결 노드 + 의미 지도 그대로이고, 이 패키지는 그 위의 **순서와 판단**만 맡는다.

## 구조

| 파일 | 무엇 |
| --- | --- |
| `rospider_mission/steps.py` | `Step`(추상: `run(ctx) → StepResult`)와 구체 단계 `sense`·`walk`·`goto`·`look`·`find`·`wait`·`report`. 새 단계는 상속 + `REGISTRY` 등록 |
| `rospider_mission/context.py` | `MissionContext` — 단계가 로봇과 말하는 유일한 통로. 토픽(`/scan` `/imu` 카메라)·서비스(`claw_move_control` `claw_navigation_manager` `semantic_mapper`)·Nav2 액션·VLM(`speech` 대역, `llm.yaml`) |
| `rospider_mission/scenario.py` | `scenarios/<이름>.yaml` → `Scenario`(단계 목록). yaml 한 줄 = 단계 하나 (`kind`·`name`·인자) |
| `rospider_mission/mission_director.py` | 노드. 서비스 `~/start`(SetString 시나리오) `~/next` `~/status` `~/abort`, 상태 토픽 `/rospider/mission/status`(JSON, latched), 보고서 `~/rospider_voice/mission/<시나리오>_<시각>.md` |
| `scenarios/house_tour.yaml` | 집 둘러보고 상자 찾기 (중간 보고 기본) |
| `launch/mission.launch.py` | 연결 노드 둘 + 공식 `navigation_controller` + `semantic_mapper` + `mission_director` (`scenario:=` `auto:=`) |
| `tools/mission_run.sh [시나리오] [auto]` | 집 월드·로봇·덧씌우기 Nav2(지도)·게이트웨이까지 띄우고 임무 한 판 + 녹화 |

대화 진행은 OpenClaw 스킬 `rospider-mission`([SKILL.md](../rospider_openclaw/skills/rospider-mission/SKILL.md), `scripts/mission.py --start|--next|--status|--abort`).
`auto:=false`로 띄우면 감독이 첫 단계 앞에서 멈추고, 사용자가 에이전트에게 "다음 단계"라고 할 때마다 한 단계씩 간다.

## 띄우기

```bash
# [컨테이너] 자동 한 판 (약 25분, 결과 보고서·사진·녹화)
bash ~/ws_official/src/rospider_mission/tools/mission_run.sh house_tour true
# 대화로 한 단계씩
bash ~/ws_official/src/rospider_mission/tools/mission_run.sh house_tour false
openclaw tui     # "집 둘러보기 시나리오 시작해" → "다음 단계 진행해" → "어디까지 했어?"
```

## 상위

[../../README.md](../../README.md)
