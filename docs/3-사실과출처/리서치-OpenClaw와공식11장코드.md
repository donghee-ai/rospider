---
id: ref-openclaw-ch11-code
title: OpenClaw와 공식 11장 코드 — 실물 없이 돌릴 수 있나 (2026-10-13 조사)
type: reference
status: active
updated: 2026-10-14
tags: [research, openclaw, large-models, llm, vlm, agent, skills]
related: [index-facts, ref-vla-rl-demo-survey, ref-repositories, index-official, doc-control-plan-no-robot]
---

# OpenClaw와 공식 11장 코드 — 실물 없이 돌릴 수 있나 (2026-10-13)

두 갈래를 조사했다. ① 우리 사본에 있는 **공식 11장 코드**(`large_models`·`large_models_examples`)가
가상 로봇에서 뜨는가 ② 제조사가 새로 미는 **OpenClaw**를 우리 컨테이너에 설치해 쓸 수 있는가.
판단·계획은 [메모 18](../4-메모/18-중간발표-1주계획.md). 여기는 확인한 사실만. 코드 행 번호는 공식 사본 커밋 `490080f` 기준.

## 1. 공식 11장 코드 (`ws_official/src/hiwonder/large_models*`)

### 1-1. 지금은 하나도 뜨지 않는다 — 비공개 `speech` 모듈

| 사실 | 근거 |
| --- | --- |
| 노드 셋과 예제 전부가 `from speech import speech`를 한다. `OpenAIAPI`·`RealTimeOpenAITTS`·`RealTimeOpenAIASR`·`awake.CircleMic`·`play_audio`·`set_volume`이 그 안에 있다 | `large_models/agent_process.py:18`, `tts_node.py:14`, `vocal_detect.py:12-13`, `large_models_examples/llm_control_move.py:9` |
| `speech`는 공식 저장소에 없다. 호스트·컨테이너 전체에서 못 찾았다 → 실물 Jetson 이미지에만 있는 SDK로 추정 (**미확인**) | 2026-10-13 검색 |
| `config.py:4`가 `import dashscope`. 컨테이너에 dashscope·openai·anthropic 없음 | `config.py`, `pip list` |
| 키는 전부 `config.py`의 빈 문자열이고 환경변수를 읽지 않는다. `:65`가 `OPENAI_API_KEY`를 빈 값으로 덮어쓴다 | `config.py:40-69` |
| 기본 LLM `gpt-4o-mini` @ `https://api.openai.com/v1`, VLM `qwen/qwen2.5-vl-72b-instruct` @ `https://openrouter.ai/api/v1`, TTS `tts-1`/`onyx`, ASR `whisper-1`. 중국어 모드는 aliyun·stepfun | `config.py:40-46` |
| 컨테이너 환경변수 `ASR_MODE=online`, `ASR_LANGUAGE=English`, `MIC_TYPE=xf`, `DEPTH_CAMERA_TYPE=aurora` → 영어 프롬프트가 쓰인다 | `docker/docker-compose.yml` official 서비스 |

`speech`의 호출면(호출부에서 역산): `OpenAIAPI(key, url).llm(query, prompt, model, enable_search, enable_think)`,
`.vllm(query, bgr_image, prompt, model)`, `.llm_tools(...)` → `(content, [id, name, args])`, `.llm_tools_result(id, data)`,
`.reset_tools()`, `play_audio`, `set_volume`, `RealTimeOpenAITTS.tts()`, `RealTimeOpenAIASR`, `awake.CircleMic.start/wakeup`.

### 1-2. 노드·예제 표

| 노드/예제 | 하는 일 | 모델 | 토픽·서비스 | 하드웨어 | 기타 의존 |
| --- | --- | --- | --- | --- | --- |
| `agent_process` | 텍스트를 LLM·VLM·tools로 넘김. 키·base_url·모델은 `SetModel`·`SetContent` 요청에 실려 옴 (`:236,:298,:323`) | 요청대로 | 구독 `/vocal_detect/asr_result`, `depth_cam/rgb/image_raw`, `~/tools_result`. 발행 `/agent_process/result`, `~/tools`. 서비스 `~/set_model` `~/set_prompt` `~/set_llm_content` `~/set_vllm_content` `~/set_tool` `~/record_chat` `~/get_chat` `~/clear_chat` `~/init_finish` | 카메라(vllm) | speech, cv_bridge |
| `tts_node` | 텍스트 → 음성 재생 | OpenAI TTS | 구독 `/tts_node/tts_text`, 발행 `/tts_node/play_finish`(Bool) | 스피커 | speech |
| `vocal_detect` | 깨움말 + 음성 인식 | OpenAI ASR | 발행 `~/asr_result` `~/wakeup` `~/angle`. 서비스 `~/set_mode`(SetInt32) `~/enable_wakeup`(SetBool) | 6마이크 `/dev/ring_mic` | speech.awake |
| `llm_control_move` | 말로 걷기. LLM이 `[direction, rotation, step]` JSON → `controller/traveling` (`:191`) | llm | agent·vocal·tts 서비스를 기다림 | 다리 | speech |
| `llm_control_move_offline` | 위와 같음, Ollama `qwen3:1.7b` | ollama | 같음 | 로컬 GPU | ollama |
| `vllm_with_camera` | 카메라 화면 설명 (`cv2.imshow`) | vllm | 카메라 | 카메라·팔 자세 | DISPLAY, wmctrl |
| `llm_visual_patrol` | 말로 선 추종 (`line_following/*` 호출) | llm | app line_following | 카메라 | — |
| `llm_color_track` | 말로 색 추적 (`object_tracking/*`) | llm | app object_tracking | 카메라 | — |
| `vllm_navigation` | 말로 장소 → `navigation_controller/set_pose`(SetPose2D) → Nav2. `vision()`은 VLM | llm + vllm | `/navigation_controller/reach_goal` | Nav2·카메라 | nav2_simple_commander |
| `navigation_controller` | SetPose2D → `BasicNavigator.goToPose` | — | `/nav_goal` `~/reach_goal` `~/set_pose` | Nav2 + AMCL | — |
| `vllm_track` (+tracker) | VLM bbox → NanoTrack 추적 | vllm | `/controller/cmd_vel` | 카메라 | **pycuda·TensorRT .engine (Jetson)** |
| `navigation_transport/*` + `automatic_pick` | Nav2 + FastSAM + 팔 집기 | llm/vllm | `automatic_pick/{pick,place,set_box}` | 팔·Nav2 | torch·ultralytics, **FastSAM-x.pt는 LFS 포인터** |
| `transport_dietitianl/*` | 집안 물건 나르기 | llm/vllm | `automatic_transport/*` | 팔·Nav2 | `xf_mic_asr_offline.voice_play`(빌드 제외), `/home/ubuntu/software/arm_pc/ActionGroups` |
| `function_calling/llm_control` | OpenAI tools 방식 에이전트, 도구 11개 (`:75-250`) | `qwen/qwen3-max` 고정 (`:1652`) | agent `~/tools`, `/amcl_pose`, line_following, arm_kinematics, buzzer | 전부 | **`:55` 모듈 수준 `pycuda; cuda.init()`** |

`large_models_msgs`: `Transport{action, object_name, float32[] position}`, `Tools{id, name, data}`, `AgentResult{string[] action, response}`;
서비스 `SetContent{platform, model, api_key, base_url, …, prompt, query, Image image}`, `SetModel{platform, model, model_type, api_key, base_url, …, enable_search, enable_think}`,
`SetTools{string[] tools}`, `SetBox{int32[] box, float64[] offset, label}`, `SetString`, `SetInt32`, `SetTransportObject`. 응답은 모두 `{success, message}`.

### 1-3. 키만으로(마이크·스피커 없이) 돌리는 길 — 공식 파일을 고치지 않고

| 막힘 | 넘는 법 |
| --- | --- |
| `speech` 없음 | 우리 `speech` 대역을 PYTHONPATH에 (보드 `Board`·`imu_calib` 대역과 같은 방식) |
| dashscope 없음 | `pip install dashscope` 또는 빈 모듈 |
| 키가 빈 문자열 | 대역 `OpenAIAPI`가 빈 키를 무시하고 환경변수에서 읽음. base_url·모델도 대역에서 바꿔 끼움 |
| 마이크 | 대역 `CircleMic.wakeup()`이 늘 False → 공식 `vocal_detect`는 정상으로 뜨고, 말 대신 `ros2 topic pub --once /vocal_detect/asr_result std_msgs/msg/String "{data: '...'}"` |
| 스피커 | 대역 TTS가 텍스트를 로그에만 남기고 바로 돌아옴 → 공식 노드가 `play_finish` 발행. 컨테이너에 aplay 없음 |
| 예제 launch가 controller·카메라·라이다를 다시 띄움 | launch 대신 `ros2 run large_models_examples <노드>` + `agent_process`·`tts_node`·`vocal_detect`를 따로 |

예제별 추가 사항: `vllm_navigation`의 장소 `position_dict`(`:72-80`, kitchen [2.8,-2.8] 등)는 Hiwonder 데모 지도 기준으로 코드에 고정 → 래퍼에서 모듈 변수를 덮어쓴다.
`navigation_controller`의 `waitUntilNav2Active()`가 **(0,0) `/initialpose`를 한 번 발행**한다 (Humble `robot_navigator.py:552-576`) → 로봇을 지도 원점에 두거나 뒤에 다시 준다.
`reach_goal`은 성공 때만 발행된다. `llm_control_move`는 동작마다 `interrupt=True` 1초 간격이라 앞 동작이 끊길 수 있고, 영어 예시 JSON이 깨져 있으며(`:84`) 결과를 `eval()`로 읽는다.
`vllm_with_camera`는 프롬프트가 비어 있고 팔을 (24:700)으로 둔 뒤 본다.
`vllm_track`·`navigation_transport`·`transport_dietitianl`은 Jetson 바이너리·가중치가 없어 **사실상 불가**.
코드에 박힌 경로: `/home/ubuntu/software/{lab_tool,actionset_editor,arm_pc}`, `/home/ubuntu/ros2_ws/src/large_models_examples/config`, `~/third_party/sherpa-onnx`, `/dev/ring_mic`, `http://localhost:11434`. `setup.py`의 `transport_dietitianl` 진입점이 가리키는 모듈이 없다.

## 2. OpenClaw

### 2-1. 본체

| 항목 | 내용 | 출처 |
| --- | --- | --- |
| 정체 | 자기 PC에서 도는 AI 에이전트. Gateway 하나에 채널·Control UI·CLI·TUI. OpenClaw Foundation(501c3) 관리. 저장소 2025-11-24 생성 | [github.com/openclaw/openclaw](https://github.com/openclaw/openclaw) |
| 라이선스 | MIT | GitHub API |
| 버전 | npm `latest` **2026.10.3** (2026-10-13) | [registry](https://registry.npmjs.org/openclaw/latest) |
| 런타임 | **Node 24.16 이상(25 미만) 또는 26.1 이상** | `docs/install/node.md` |
| 설치 | `npm install -g openclaw@latest`, 또는 `curl -fsSL https://openclaw.ai/install.sh \| bash`, Docker `ghcr.io/openclaw/openclaw` | README, `docs/install/docker.md` |
| Gateway | 포트 18789, `bind` 기본 loopback, 토큰 인증. `openclaw gateway run` | `docs/gateway/` |
| UI | `openclaw tui`, `openclaw dashboard`(웹), 단발 `openclaw agent --message "..."` | Hiwonder README |
| HTTP API | OpenAI 호환 `/v1/chat/completions`, 기본 꺼짐 (`gateway.http.endpoints.chatCompletions.enabled`) | `docs/gateway/openai-http-api.md` |
| 스킬 형식 | `<workspace>/skills/<이름>/SKILL.md`, YAML 앞부분 `name`(소문자·숫자·하이픈)·`description` 필수, `metadata.openclaw.requires.bins/env`, 본문에 `{baseDir}`. 기본 workspace `~/.openclaw/workspace` | `docs/tools/creating-skills.md` |
| 스킬 실행 | 에이전트가 SKILL.md를 읽고 내장 `exec`로 쉘 명령을 돌림. `/skill 이름`으로 직접 호출 가능 | 같은 문서 |
| exec 기본값 | gateway 호스트에서 `security=full`, `ask=off` — **승인 없이 아무 쉘 명령** | `docs/tools/exec-approvals.md` |
| 이미지 | 내장 `view_image`가 로컬 이미지를 모델에 | `docs/tools/index.md` |
| Claude | `anthropic/<id>` 형식. `anthropic/claude-sonnet-5-5`, `anthropic/claude-opus-5-5` 문서에 있음 | `docs/providers/anthropic.md` |
| 로컬 모델 | Ollama는 네이티브 baseUrl(`/v1`이면 도구 호출 깨짐). vLLM·SGLang은 OpenAI 호환 | `docs/providers/ollama.md`, `vllm.md` |
| Hiwonder 쪽 | 튜토리얼은 OpenAI 키 + `openai/gpt-5.4` 예시. 출고 때 미리 설치. ROSpider 언급 없음 | [openelab 튜토리얼](https://openelab.io/blogs/robotics/rosorin-pro-openclaw-applications) |
| ROSpider 지원 | 뉴스 한 건에 "OpenClaw compatibility"라는 말만. ROSpider용 스킬 **미확인** | [letsdatascience](https://letsdatascience.com/news/rospider-integrates-tof-lidar-and-openclaw-2e5ec1bc) |

### 2-2. Hiwonder/OpenClaw 저장소 (커밋 `1b4d65d`, 2026-04-03)

LICENSE 파일 없음(README "educational and research purposes", package.xml `license TODO`). 내용: `skills/` 7개, ROS 패키지 `openclaw_controller`(ament_python, 노드 8개), 에이전트 규칙 `MEMORY.md`·`USER.md`(중국어).

| 스킬 | 동작·ROS 인터페이스 | 상태 확인 |
| --- | --- | --- |
| `claw_move_control` | `/claw_move_control/chassis_command`(String `'forward 1, stop 0.5, backward 2'`) → 노드가 `/controller/cmd_vel`에 시간 기반 Twist(직진 0.15 m/s, 회전은 0.15 m/s + 0.45 rad/s 원호, 동작 사이 0.5초 정지) | `/claw_move_control/move_status`(Trigger). 문서는 stop/moving, **코드는 끝나면 `finished`** |
| `claw_navigation_manager` | `set_pose`(interfaces/SetString, 장소 이름) · `list_positions` · `get_navigation_mode`. normal 모드는 `navigation_controller/set_pose`(SetPose2D), 공장·커뮤니티 모드는 `/request_waypoint`(Int32) | `navigation_status` 폴링(ready / moving to X / finish). 도착은 `navigation_controller/reach_goal` |
| `ros2-cam-subscribe` | `cam_subscribe.sh`(zsh, `source ~/.zshrc`) → `subscribe_and_save.py --topic /depth_cam/rgb0/image_raw` 한 장 jpg. `--xyxy` 상자, `object_box.py` | 없음 |
| `claw_arm_group_control` | `/claw_arm_group_control/arm_group_control`(voice_pick/give/init/camera_up) | `arm_group_status` |
| `claw_object_track` | `get_box`(정규화 xyxy String), `stop_track` | `track_status` |
| `claw_track_and_grab` | `start, set_color, start_pick, place, init_pose` (kinematics 서비스) | `pick_status` |
| `basket_and_exp_transport` | `/apriltag_control_node/pick_exp, place_exp, pick_basket, place_basket` | `get_arm_status` |

- 장소 파일 `navigation_position.yaml`: `navigation_positions: {이름: {x, y, roll, pitch, yaw}}`, 영어·중국어 이름 둘 다. yaw 단위는 도로 추정(**미확인**)
- `claw_tts`는 `/mission/finish` → `/tts_node/tts_text`. `claw_voice`는 음성 인식 결과를 Gateway `/v1/chat/completions`(model `openclaw/default`)로
- 센서 → LLM: 별도 VLM 노드 없음. 스킬이 사진을 저장하면 메인 모델(비전 지원)이 본다
- 그대로 붙이면 걸리는 것: launch가 ROSOrin 이미지 환경변수·패키지(`rosorin_description`)에 의존 → 노드는 `ros2 run`으로. yaml 경로 `/home/ubuntu/ros2_ws/src/openclaw_controller/config` 고정. 노드 대부분이 시작 때 `/init_pose/init_finish`를 기다림. MEMORY.md `navigationstatus` vs 코드 `navigation_status`. SKILL 규칙 "finish 아니면 기다려라"인데 시작 상태가 `ready`라 끝없이 기다릴 수 있음. 스킬 이름에 밑줄 — 현재 이름 규칙에서 거부되는지 **미확인**
- 우리 ws와 맞는 것: `interfaces/srv` SetString·SetPose2D 있음. `large_models_examples/navigation_controller.py`의 `~/set_pose`·`~/reach_goal`. `/controller/cmd_vel`(0.12 m/s 한계). 카메라는 공식 ROSpider `/depth_cam/rgb/image_raw`(ROSOrin은 `rgb0`)

### 2-3. 설치 (Ubuntu 22.04 Humble 컨테이너, x86)

공식 Docker 이미지는 부적합 — exec가 Gateway 컨테이너 안에서 돌아 ROS가 없으면 스킬이 안 된다. **ROS 컨테이너 안에 npm으로.**

```bash
curl -fsSL https://deb.nodesource.com/setup_24.x | bash - && apt-get install -y nodejs   # v24.16+
npm install -g openclaw@2026.10.3        # npm 11.16+면 --allow-scripts=openclaw
export ANTHROPIC_API_KEY=...
openclaw onboard --non-interactive --accept-risk --skip-health --mode local \
  --auth-choice apiKey --anthropic-api-key "$ANTHROPIC_API_KEY" --gateway-bind loopback
openclaw models set anthropic/claude-sonnet-5-5
# ROS를 source한 셸에서 gateway를 띄워야 exec가 ROS 환경을 물려받는다 (systemd 없음 → --install-daemon 안 씀)
openclaw gateway run &  ;  openclaw skills list --eligible
```

`~/.openclaw/openclaw.json`(json5): `agents.defaults.model.primary: "anthropic/claude-sonnet-5-5"`, `gateway: {port: 18789, bind: "loopback", auth: {mode: "token"}, http: {endpoints: {chatCompletions: {enabled: true}}}}`, `update.checkOnStart: false`.

### 2-3-1. 구독으로 쓰기 — 해 본 결과 (2026-10-14)

| 경로 | 결과 | 근거 |
| --- | --- | --- |
| setup-token (`claude setup-token` → `openclaw models auth login --provider anthropic --method setup-token`) | **실패.** 새로 만든 토큰 둘 다 Anthropic이 401 `OAuth access token is invalid`. 그 전에 온보딩이 남긴 프로필 모드 `api_key`를 `token`으로 바꿔야 호출까지는 간다 | 게이트웨이 로그. 같은 보고: [OpenClaw #9095](https://github.com/openclaw/openclaw/issues/9095), [#23538](https://github.com/openclaw/openclaw/issues/23538)(not planned 종료). 공식 문서도 새 설정은 API 키를 권함 ([docs](https://docs.openclaw.ai/providers/anthropic)) |
| **Claude CLI 백엔드** (컨테이너에 `@anthropic-ai/claude-code` 2.1.296 설치, 사용자가 그 안에서 `/login`, 모델에 `agentRuntime: {id: claude-cli}`) | **성공.** `openclaw agent` 답, OpenAI 호환 API로 글·영상 모두 응답 (Opus 5.5, 생각 medium 기본) | 2026-10-14 00:40 KST 시험. 사용량은 구독 한도에서 차감 |

여러 에이전트를 두면 `models auth login`에 `--agent`가 필요하고, 인증 프로필은 에이전트마다 따로다.

### 2-4. 위험

- 기본 설정에서 LLM이 승인 없이 컨테이너 셸을 실행. `bind` loopback 유지, 18789 외부 공개 금지, ClawHub 스킬 설치 안 함. 2026년 초 악성 스킬 공급망·Gateway RCE CVE(CVE-2026-25253, -32922 등) 보도 — 2차 출처끼리 엇갈려 세부 **미확인** ([bitdoze](https://www.bitdoze.com/openclaw-security-guide/), [clawdocs](https://clawdocs.org/security/known-vulnerabilities))
- Hiwonder 저장소 라이선스 미명시 → 재배포 조건 **미확인**
- 릴리스가 매일 나옴 → 버전 고정
- 비전 요청마다 API 비용

### 2-5. rosclaw (PlaiPin)

OpenClaw 플러그인(TypeScript, Apache-2.0) → rosbridge(`ws://localhost:9090`) 또는 rclnodejs. 범용 도구 `ros2_publish/subscribe_once/service_call/camera_snapshot/list_topics`, `/estop`.
마지막 커밋 2026-03-03, README에 "major re-architecture" 공지, README가 말하는 `packages/rosbridge-client`가 없음, 플러그인 SDK 타입을 자체 흉내 → 2026.10 호환 **미확인**.
카메라 도구가 `CompressedImage` base64를 **텍스트로** 돌려줘 모델이 이미지를 못 본다. 이번 시연에는 부적합. ROSClaw 논문(arXiv 2603.26997)은 설계 논문, 코드 링크 없음.

## 상위

[README.md](README.md)
