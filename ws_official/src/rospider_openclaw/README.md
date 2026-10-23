---
id: pkg-openclaw
title: rospider_openclaw
type: package
status: draft
updated: 2026-10-23
tags: [ros2, package, openclaw, agent, llm, skills]
related: [index-official, pkg-virtual-hw, pkg-sim-overlay, ref-openclaw-ch11-code, doc-midterm-plan, doc-console-ui]
---

# rospider_openclaw

OpenClaw(자기 PC에서 도는 오픈소스 AI 에이전트, MIT) 위에서 **자연어로 가상 ROSpider를 시키는** 연결 층.
제조사가 ROSOrin Pro에 공식 통합한 [Hiwonder/OpenClaw](https://github.com/Hiwonder/OpenClaw)의 노드·스킬을
ROSpider 공식 스택(가상 하드웨어) 토픽에 맞춰 옮겼다. 조사·근거는
[리서치-OpenClaw와공식11장코드](../../../docs/3-사실과출처/리서치-OpenClaw와공식11장코드.md) 2절, 계획은 [메모 18](../../../docs/4-메모/18-중간발표-1주계획.md).

OpenClaw 본체는 컨테이너에 npm으로 설치돼 있다 (2026.10.3, Node 24 — `docker/Dockerfile.official`에 넣는 것은 미정, 지금은 손으로).
모델은 `rospider_virtual_hw/config/llm.yaml`의 `anthropic.llm_model` 한 곳, 키는 `ANTHROPIC_API_KEY`.

## 원본과 다른 점

| 원본 (ROSOrin Pro, 바퀴) | 여기 (ROSpider, 다리, 가상) |
| --- | --- |
| 직진 0.15 m/s, 회전은 0.15 m/s + 0.45 rad/s 원호 | [config/openclaw.yaml](config/openclaw.yaml) — 느린 다리 로봇 값, 제자리 회전, 한 동작 시간 상한 |
| 끝난 상태 `finished`(문서는 `stop`) | 문서대로 `stop` |
| 장소 yaml 경로가 `/home/ubuntu/...`로 고정 | 파라미터 `places`, 기본은 `rospider_sim_overlay/config/places_tb3_house.yaml` (공식 11.3.5 래퍼와 같은 파일) + 별칭 |
| 노드가 `/init_pose/init_finish`를 기다림 | 기다리지 않음 |
| 공장·커뮤니티 모드(`/request_waypoint`) | 없음 (normal만) |
| 카메라 스킬이 zsh + `~/.zshrc`, 토픽 `rgb0` | bash + setup.bash, `/depth_cam/rgb/image_raw` |
| 스킬 이름에 밑줄 | 하이픈 (현재 OpenClaw 이름 규칙) |
| — | 새 스킬 `rospider-sense`: 라이다 구역별 최단 거리 + IMU 롤·피치 한 줄 |

## 노드

| 실행 파일 | 토픽·서비스 (원본 이름 그대로) |
| --- | --- |
| `claw_move_control` | 구독 `/claw_move_control/chassis_command`(String `forward 2, stop 0.5, left 1`), 서비스 `~/move_status`(Trigger: stop/moving) → `/controller/cmd_vel`. 걷기 시작 때 팔을 보행 자세(앞 보기, `walk_arm_pose`)로 — `claw_navigation_manager` 출발 때도 같다 (ADR-0012) |
| `claw_navigation_manager` | 서비스 `~/set_pose`(SetString 이름) `~/navigation_status`(ready/moving to X/finish) `~/list_positions` `~/get_navigation_mode` → 공식 `navigation_controller/set_pose`, 도착 `navigation_controller/reach_goal` |

## 스킬 (`skills/`, `~/.openclaw/workspace/skills/`에 링크)

| 스킬 | 무엇 |
| --- | --- |
| `claw-move-control` | 시간 기반 걷기 (상태 확인 → `--once` 발행 → 끝 확인) |
| `claw-navigation-manager` | 이름 붙인 장소로 (`scripts/navigate.py --list/--status/--go --wait`) |
| `ros2-cam-subscribe` | 팔 카메라 한 장 저장 → 모델이 본다 (`--xyxy`로 상자) |
| `rospider-sense` | `/scan` 앞·왼·오른 60° 최단 거리, `/imu` 롤·피치·회전 속도 JSON |
| `rospider-semantic-map` | 탐색 중 기억한 물건 찾기·목록·지금 보기·그 앞으로 가기 (`scripts/where.py`) — `semantic_mapper` 노드 |

## 의미 탐색 (장면 6, 코드만 — 미시험)

| 파일 | 무엇 |
| --- | --- |
| `semantic_mapper` (노드, [config/semantic_mapper.yaml](config/semantic_mapper.yaml)) | 주기마다(또는 `~/look`) 팔 카메라 RGB를 VLM(`llm.yaml` 뒷단)에 보여 `{room, objects:[{name,cx,cy}]}`를 받고, 그 화소의 깊이(16UC1 mm 중앙값) → 카메라 틀 3D → TF로 지도 틀. 같은 이름이 0.6 m 안이면 합침. 기억 `~/rospider_voice/semantic_map.yaml`, 마커 `/rospider/semantic_markers`, `~/find`(SetString) `~/list` |
| `console` | ROSpider 콘솔 — 한 화면: 가운데 팔 카메라·시뮬 추정/참값/오차 표·작은 SLAM 지도(누르면 크게, Vizanti 지도·조종으로 전환)·조종·지도 세션·임무·기억, 오른쪽 사이드바 OpenClaw `main` 대화(`openclaw agent --json`으로 답과 도구 활동 요약). 사용자 경험은 OpenClaw Control UI 문서·REA 모듈 목록에서 옮김(도구 활동 줄·막힌 이유·초안 보존·오류 띠·따라 내려가기·상태 칩 하나). 파일은 넷: `console.py`(ROS 노드) · `console_web.py`(aiohttp 경로) · `console_ops.py`(지도 세션·에이전트 subprocess) · `console_map.py`(지도 그림, 시뮬 전용 채점 `MapScorer` — `world_sdf` 파라미터가 비면 안 만듦). 경로는 파라미터 `tools_dir`·`maps_dir`(기본은 설치 공간에서 찾음). 포트 18800(+Vizanti 5000, rosbridge 5001). 설계 메모 [19](../../../docs/4-메모/19-콘솔UI설계.md) |
| [launch/explore.launch.py](launch/explore.launch.py), [config/explore.yaml](config/explore.yaml) | 외부 `explore_lite`(프런티어 탐색 → Nav2) + 의미 지도. 먼저 `overlay odom:=leg slam:=cartographer nav:=legged_slam` |

에이전트 규칙은 [workspace/AGENTS.md](workspace/AGENTS.md) (상태 먼저, 0.3 m 안이면 전진 금지, 한 번만 발행, 비상 정지).

## 띄우기

```bash
# [컨테이너] 로봇 스택(stack.sh world/robot[, overlay nav:=legged map:=…])이 떠 있는 상태에서
P=~/ws_official/src/rospider_openclaw/tools
$P/openclaw_run.sh setup       # 처음 한 번 (키 필요)
$P/openclaw_run.sh nodes       # 연결 노드
$P/openclaw_run.sh gateway     # 게이트웨이 (ROS 환경을 물려받음, loopback)
$P/openclaw_run.sh tui         # "앞으로 3초 걷고 뭐가 보이는지 말해 줘"
$P/openclaw_run.sh stop
```

## 도구 (`tools/`)

| 파일 | 무엇 |
| --- | --- |
| `openclaw_run.sh {setup\|nodes\|gateway\|tui\|ask\|stop}` | OpenClaw 설정·연결 노드·게이트웨이 |
| `openclaw_scene.sh "<지시>" [이름]` / `default` | 에이전트에게 한국어 지시, 대화 기록 + 참값 전·후 (`compare/scenes/openclaw_*.txt`) |
| `scene5_run.sh` | 장면 5 한 번에 (지도 있는 Nav2 + 노드 + 게이트웨이 + 녹화 + 지시 둘) |
| `scene124_run.sh` (`SCENES=`) | 공식 11장 장면 1·2·4를 실제 모델로, 답·영상 저장 |
| `explore_run.sh <판> [월드] [분]` (`SLAM_EXTRA= KEEP= BAG=`) | 자동 탐색 한 판: 스택 정리(지도·AMCL 노드까지) → 한 바퀴 둘러보기 → 삼값 지도 → explore_lite + 의미 지도 → 저장·채점·기록 |
| `explore_probe.py` | 삼값 지도·로봇 칸·가장 가까운 빈 칸 (explore_lite가 보는 대로) |
| `semantic_query_scene.sh [이름]` | 기억 조회 → 그 앞으로 Nav2 → 사진 → 에이전트에게 같은 지시 |
| `terrain_scene.sh stairs\|slope\|both` (`GAIT=traveling HEIGHT= STRIDE= TAG=`) | 험지 계단·경사 + IMU 롤·피치 CSV + 녹화 |
| `night_chain*.sh` | 밤샘 묶음 (실험-0026) |

## 보안

게이트웨이는 loopback·토큰, 18789 포트는 밖으로 안 연다. ClawHub 스킬은 설치하지 않는다. OpenClaw의 `exec`는 기본으로
승인 없이 셸을 실행하므로 AGENTS.md로 범위를 묶고, 필요하면 `exec-approvals` allowlist를 건다 (리서치 문서 2-4절).

## 상위

[../../README.md](../../README.md)
