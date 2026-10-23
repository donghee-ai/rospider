---
id: pkg-virtual-hw
title: rospider_virtual_hw
type: package
status: active
updated: 2026-10-24
tags: [ros2, package, virtual-hardware, official, simulation]
related: [index-official, pkg-sim-description, pkg-gazebo, ref-repositories, exp-0025, pkg-virtual-hw-tools-compare]
---

# rospider_virtual_hw

공식 ROSpider 스택을 **고치지 않고** 시뮬에서 돌리기 위한 가상 하드웨어. 실물의 보드·라이다·카메라
드라이버 자리에 들어가고, x86에서 못 여는 공식 aarch64 `.so`를 ARM64 컨테이너에 대신 실행시킨다.
폴더 전체 설명은 [ws_official/README.md](../../README.md).

## 가로채기 (`sitecustomize` → `so_hook`)

파이썬이 뜰 때 `sitecustomize.py`가 읽히고, 환경변수가 있으면 공식 모듈 넷의 import만 바꾼다.
공식 파일은 그대로다.

| 환경변수 | 바뀌는 공식 모듈 | 대신 |
| --- | --- | --- |
| `ROSPIDER_SO_SERVER=127.0.0.1:5601` (x86에서만) | `kinematics.kinematics`, `arm_kinematics.forward_kinematics`, `arm_kinematics.inverse_kinematics` | 원격 대리 — 호출을 `tools/so_server.py`(ARM64, 연결마다 자식 프로세스)로 보낸다. 다리 IK는 순수 함수라 결과를 기억해 다시 쓴다 (값이 같다) |
| `ROSPIDER_SIM_BOARD=1` | `ros_robot_controller.ros_robot_controller_sdk` | `sim_board.Board` |

## 시뮬 보드 (`sim_board.Board`)

공식 SDK `Board`와 같은 메서드·인자·반환 모양.

| 실물 | 시뮬 |
| --- | --- |
| 버스 서보 위치 명령 (시간, [[ID, 펄스]]) | 서보마다 따로, 지금 자리에서 목표까지 그 시간 동안 고르게 → `sim_*_position` 200 Hz. ID·방향은 공식 `kinematics/config.py`(다리)·`servo_controller.yaml`(팔·그리퍼) — [servo_map.py](rospider_virtual_hw/servo_map.py). 공식 팔 자세(`ARM_POSES`: 보행용 앞 보기·지도용 아래 보기)도 그 파일 한 곳 (ADR-0012) |
| 서보 위치 되읽기 | 시뮬 실측 관절각 → 펄스 |
| IMU (g, °/s, 칩 축) | 시뮬 IMU 250 Hz 샘플 평균. 가속도는 공식 보정 파일로 보정되는 칩처럼 `SM⁻¹·(참값 + bias)` |
| 부저·LED·OLED | 로그 |
| 배터리·버튼·게임패드·SBUS·서보 전압·온도 | 없음 (None) — 값이 미확인이라 지어내지 않는다 |

실험용 `ROSPIDER_SIM_IMU_EXTRA_YAW_DEG`: 칩이 URDF보다 더 돌아 붙었다고 치고 돌려 낸다 (기본 0).

## 공식 11장 음성 SDK 대역 (`speech/`)

공식 `large_models`·`large_models_examples`(위키 11장)는 저장소에 없는 비공개 SDK `speech`를 import해서
그대로는 하나도 뜨지 않는다 ([리서치-OpenClaw와공식11장코드](../../../docs/3-사실과출처/리서치-OpenClaw와공식11장코드.md) 1절).
이 패키지의 `speech/`가 같은 이름·호출면의 대역이다 — ws_official을 source하면 import된다
(실물 Jetson에는 ws_official을 깔지 않으니 진짜와 안 겹친다).

| 공식이 부르는 것 | 대역 |
| --- | --- |
| `speech.OpenAIAPI(key, url).llm / .vllm / .llm_tools / .llm_tools_result / .reset_tools` | 넘어온 키·주소는 무시, [config/llm.yaml](config/llm.yaml)의 제공자(`anthropic`·`openai` 호환·`mock`)와 모델. 키는 환경변수 `ANTHROPIC_API_KEY`·`OPENAI_API_KEY` (compose가 넘김). 영상은 JPEG로 줄여 보냄. 도구 호출은 OpenAI tools JSON → 제공자 형식 |
| `speech.RealTimeOpenAITTS().tts(text)` | 말 대신 글 — `~/rospider_voice/out/tts.log`·`last_reply.txt`, 글자 수만큼 잠깐 기다림 |
| `awake.CircleMic(...).wakeup()`, `speech.RealTimeOpenAIASR().asr()` | `~/rospider_voice/in/*.txt`가 생기면 깨어나 그 글을 "들은 말"로 (`tools/say.py "..."`) — 공식 깨움·녹음·발행 흐름을 그대로 탄다 |
| `play_audio`·`set_volume` | 로그만 |
| 오프라인(sherpa-onnx·Ollama) | 대역 없음 — `ASR_MODE=online` |

띄우기는 `tools/llm_run.sh {voice|move|camera|nav <지도>|stop}` ([COMMANDS 12절](../../COMMANDS.md)).
공식 `config.py`가 `import dashscope`를 해서 공식 이미지에 `dashscope`·`anthropic`·`openai`를 넣었다 (`docker/Dockerfile.official`).

## 노드·launch

| 이름 | 무엇 |
| --- | --- |
| `ld19_sim` (노드 `LD19`) | `/sim/scan` → `/scan_raw` (공식 LD19 드라이버 배열: 0~2π, 반시계, 뒤 120~240° NaN, mm 단위, 시스템 시각) |
| `aurora_sim` (노드 `/aurora/aurora930_node`) | `/sim/camera/*` → `/depth_cam/{rgb,depth}/{image_raw,camera_info}` (깊이 16UC1 mm, 150~4000 mm) |
| `launch/sim_world.launch.py` | Gazebo + 몸(시뮬 URDF, 컨트롤러 매니저 `sim_controller_manager`) + `/sim/*` 토픽·참값 서비스 |
| `launch/robot.launch.py` | 공식 `slam/launch/include/robot.launch.py`의 대역 — 공식 `controller.launch.py`·rf2o·init_pose는 그대로 include, 라이다·카메라 드라이버만 대역 |

| 시뮬 쪽 이름 (실물에 없음) | 무엇 |
| --- | --- |
| `/sim/scan`, `/sim/imu`, `/sim/camera/{image,camera_info,depth_image}` | 센서 원본 |
| `/sim_joint_state_broadcaster/joint_states` | 관절 실측 |
| `/sim_{leg,arm,gripper}_position/commands` | 관절 위치 명령 (ForwardCommand, [config/sim_controllers.yaml](config/sim_controllers.yaml)) |
| `/sim/ground_truth`, `/sim/set_model_pose` 등 | 예전 스택 `sim_services_node` |

**시간 기준.** Gazebo는 시뮬 시간, 공식 노드는 실물처럼 벽시계로 돈다. 시뮬이 느려지면 둘이 어긋나므로 가상 보드는 자이로를
최근 0.5 s의 시뮬/벽시계 시간 비로 곱해 벽시계 1초당 값으로 낸다 — 안 하면 EKF 회전이 1/r배 ([실험-0025](../../../docs/2-우리가한것/실험-0025-시간기준과공정비교.md)).
`tools/timebase_test.sh`로 r을 바꿔 확인한다.

## 공용 토픽 이름 (`topics.py`)

공식 노드가 정한 토픽 이름(`/controller/cmd_vel`·`/controller/traveling`·`/servo_controller`·`/depth_cam/rgb/image_raw`·`/scan`·`/imu`)과 우리 이동 명령 토픽은 [topics.py](rospider_virtual_hw/topics.py) 한 곳이다. 시뮬 토픽(`/sim/*`)은 ws의 `rospider_sim_client.contract`에서 가져온다. 노드·도구·스킬은 `from rospider_virtual_hw import topics`로 읽고 문자열을 다시 적지 않는다 (AGENTS.md 5절, 2026-10-23).

## 시험 도구 (`tools/`)

| 파일 | 무엇 |
| --- | --- |
| `stack.sh {world\|robot\|overlay\|stop-overlay\|stop-robot\|stop}` | 띄우기·끄기. `world … legs:=trajectory`면 다리 제어기를 궤적 제어기로(시뮬용 보행 모드, 실험-0026) |
| [`compare/`](tools/compare/README.md) | 공정 비교 판 보조 스크립트 20개 (감시기·탐침·묶음·장면·멈춤) — 결과물 폴더 `ws_official/compare/`에서 옮김 |
| `walk_check.py --vx --vy --wz --seconds` | `/controller/cmd_vel`로 걷고 참값으로 이동·회전 (누적) |
| `contact_probe.py [초]` | 바닥 접점 — 발끝 구(`tibla_*_tip`) 최저점의 월드 높이(최소값이 디딤 깊이), 몸 롤·피치, 다리 관절 명령−실제 (실험-0026) |
| `measure.py -- <명령>` | 공식 예제 하나를 돌리며 몸 이동·높이·롤·피치 |
| `app_client.py <앱> --mode [--bool]` | 휴대폰 앱 대역 (들어가기·모드·하트비트) |
| `arm_check.py` | 펄스 명령 → 공식 FK와 **생성 URDF**(손끝 공식 값) 손끝의 변위 비교 + 공식 IK 틀 원점 추정 (공식 `/tf`는 공식 URDF라 안 씀) |
| `official_pick.py [dx dy yaw°] [--assist] [--find] [--walk D]` | 공식 IK + 공식 서보 명령으로 바닥 블록 집기 (실험-0027). 블록은 참값으로 놓고, `--find`면 관찰 자세에서 `block_finder`(공식 카메라 틀)로 찾은 자리를, `--walk D`면 D m 앞에 둔 블록을 멀리서 찾아 공식 traveling 걸음 수로 돌고 걸어가 집는다, `--stack N`이면 블록 N개를 차례로 집어 탑 네모(카메라, 0.45 m에서 봄)에 한 기둥으로 쌓는다(앞 0.45 m에서 방향 맞춘 뒤 곧게 들어가기). `--odom`이면 로봇 자세도 참값 없이 /odom(덧씌우기 다리 오도메트리 필요 — 공식 EKF는 제자리 회전에서 발산)으로, 둘러보기로 블록·네모를 모은다. `--survey`는 둘러보기만. 비껴 놓아 허용 오차를 본다 |
| `reset_pose.py x y yaw [z]` | 순간이동 |
| (중계) | `/cmd_vel` → `/controller/cmd_vel`은 `ros2 run rospider_sim_overlay cmd_vel_relay` 하나 (배율 파라미터로 느리게도). 예전 `cmd_relay.py`·`compare/cmd_relay_slow.py`는 2026-10-23 합침 |
| `slam_run.sh`, `slam_overlay_run.sh`, `nav_run.sh`, `nav_leg_run.sh`, `nav_overlay_run.sh`, `balance_try.sh`, `slope_balance.sh`, `odom_test.sh` | 실험-0024 절차 (공식·덧씌우기 지도·길찾기, 균형, 오도메트리) |
| `features_test.sh`, `color_test.sh`, `grab_test.sh`, `lab_measure.py` | 공식 예제·앱 점검, 색 시험 월드의 LAB 값 재기 (실험-0024) |
| `compare.sh <slam\|nav> <official\|overlay[_변형]> <월드> <판>` | 공정 비교 한 판 — 같은 길·같은 채점 (실험-0025). 환경변수 `POSE=`(공식 내장 자세) `ARM=slam`(공식 지도 팔 자세) `SLAM_EXTRA=`(Cartographer 덧붙임) |
| `compare_old.sh` | 같은 비교를 예전 스택 컨테이너(rospider-dev)에서 (docker cp로 넘겨 씀) |
| `timebase_test.sh "r …"` | Gazebo 실시간 비율을 바꿔 가며 직진·회전 — 시간 기준 점검 (실험-0025) |
| `odom_log.py`, `odom_jitter.py` | `/odom` 대 참값을 1초마다 CSV로 / 짧은 창 흔들림 |
| `truth_odom.py` | 진단용 — 참값을 `/odom`·TF로 (EKF 대신) |
| `bag_slam.sh <bag> <lua 변형\|none> <결과> [배속]`, `odom_tf.py` | 기록(bag) 재생으로 Cartographer 설정만 바꿔 지도 채점 (다른 도메인, 돌고 있는 스택과 안 섞임) |
| `so_server.py` | ARM64 `.so` 서버 (docker compose `official-so`) |
| `llm_run.sh`, `say.py` | 공식 11장 노드 띄우기, 말 대신 글 넣기·답 보기 (위 "음성 SDK 대역") |

### 화면 캡처 (보고·강의 자료)

가상 화면 `:99`(`view.sh`와 같은 화면)에서 찍는다. 컨테이너에 `ffmpeg`·`imagemagick`·`xdotool`이 있어야 한다.

| 파일 | 무엇 |
| --- | --- |
| `capture.sh gazebo` / `rviz <설정>` | 캡처용 창을 테두리 없이 전체 화면으로 (Gazebo는 [config/capture_gui.config](config/capture_gui.config) — 3D 화면만) |
| `capture.sh still <png>` / `clip <mp4> <초>` / `lapse <mp4>` | 한 장 / 녹화 / 빨리 감기(초당 1장 → 30배속). `VIEW=rviz`면 RViz 3D 화면만 잘라 냄 |
| `gz_cam.py --azimuth --dist --height [--track]` | Gazebo 카메라를 로봇 기준 자리로 (참값 위치), `--track`이면 따라감 |
| `topic_rec.py <영상 토픽> <mp4>` | 영상 토픽 녹화 (공식 앱 처리 영상 `~/image_result` 등) |
| `scenes.sh <장면>` | 장면 묶음: `hero` `walk` `line` `track`(색 시험 방), `house` `slam_ours` `slam_official` `nav`(집 월드) — 바깥 화면과 앱 처리 영상을 옆으로 붙인다 |
| `config/capture_{sensors,map,nav}.rviz` | 캡처용 RViz 설정 (`view.rviz`에서 패널을 뺀 판) |

## 상위

[../../README.md](../../README.md)
