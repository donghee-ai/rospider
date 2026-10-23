---
id: ref-vla-rl-demo-survey
title: VLA·강화학습·시연 시나리오 조사 — 실물 없이 1주 (2026-10-13)
type: reference
status: active
updated: 2026-10-13
tags: [research, vla, rl, vlm, demo, navigation, exploration]
related: [index-facts, doc-control-plan-no-robot, doc-rl-judgement, ref-hexapod-research, ref-repositories]
---

# VLA·강화학습·시연 시나리오 조사 (2026-10-13)

중간 발표(1주 뒤, 실물 없음, 시뮬만, RTX 3090 Ti 24 GB 한 장)를 앞두고
"OpenClaw·VLA·강화학습 같은 방식으로 로봇을 조종한다"는 지시에 맞춰 공개 정보를 조사했다.
판단과 계획은 [메모 18](../4-메모/18-중간발표-1주계획.md)에 있다. 여기는 **사실과 출처**만.
**미확인**으로 표시한 것은 원문을 못 봤거나 우리 로봇에서 안 해 본 것이다.

## 1. VLA 후보 (3090 Ti 24 GB 기준)

| 후보 | 가중치 | 추론 VRAM | 입력 → 출력 | 새 로봇에 쓰려면 | 판정 (1주) | 출처 |
| --- | --- | --- | --- | --- | --- | --- |
| NaVILA (RSS 2025) | 공개, Apache-2.0, `navila-llama3-8b-8f` | 표기 없음. 8B라 bf16 약 16 GB+ (미확인) | 전방 RGB 8프레임 + 지시문 → "앞으로 75 cm" 같은 말로 된 중간 명령. 실행은 별도 RL 보행 정책 | 평가는 Habitat 0.1.7 소스 빌드. 중간 명령 → Nav2·cmd_vel 연결 코드 필요 | 연구급. 설치만 며칠 | [GitHub](https://github.com/AnjieCheng/NaVILA), [HF](https://huggingface.co/a8cheng/navila-llama3-8b-8f) |
| InternVLA-N1 / StreamVLN (2025~26 VLN) | N1은 HF 공개, CC-BY-NC-SA. StreamVLN 가중치 미확인 | N1 저장소 16.8 GB, 7B급 | RGB(+깊이) → 경로점·이동 | 시뮬 데이터로 학습, 실세계 직접 적용 주장. 우리 로봇은 미확인 | 1주 시연엔 무리 | [N1](https://huggingface.co/InternRobotics/InternVLA-N1-DualVLN), [StreamVLN](https://arxiv.org/pdf/2507.05240) |
| OpenVLA-OFT | 공개 | 약 16~18 GB | 3인칭 + 손목 카메라 + 관절 → 행동 묶음 | 학습 GPU당 27~80 GB | 불가 | [GitHub](https://github.com/moojink/openvla-oft) |
| π0 / π0.5 (openpi) | 공개 | >8 GB (4090 예시), 37 GB 보고도 있음 | 여러 카메라 + 상태 → 행동 묶음 | LoRA 학습 >22.5 GB. 공식 지원 Ubuntu 22.04 | 경계선, 비권장 | [GitHub](https://github.com/Physical-Intelligence/openpi), [이슈 599](https://github.com/Physical-Intelligence/openpi/issues/599) |
| SmolVLA (LeRobot) | 공개, 450M | 소비자 GPU·CPU | 여러 카메라 + 상태 + 지시문 → 행동 묶음 | 미세조정 필수. 시연 약 50회 권장(25회는 실패). 20k 스텝에 A100 약 4시간 | 하드웨어상 유일하게 가능. 팔 카메라 하나뿐, Gazebo 집기는 DetachableJoint라 의미 약함 → 향후 | [문서](https://huggingface.co/docs/lerobot/smolvla), [사용기](https://medium.com/correll-lab/fine-tuning-smolvla-for-new-environments-code-included-af266c56d632) |
| GR00T N1.7 | 공개, NVIDIA Open Model License | 16 GB+ | 카메라 + 상태 → 상대 말단 행동 | `NEW_EMBODIMENT`, LeRobot v2 데이터. 학습 40 GB+ | 불가 | [GitHub](https://github.com/NVIDIA/Isaac-GR00T) |
| Gemini Robotics On-Device 2 | 비공개(신뢰 테스터) | — | — | — | 불가 | [모델 카드](https://deepmind.google/models/model-cards/gemini-robotics-on-device-2/) |
| **Gemini Robotics-ER 2** (API) | API 전용 `gemini-robotics-er-2-preview`. 1.6은 2026-08-31 폐기 | 클라우드 | 이미지·영상 + 지시문 → 2D 점 [y,x] (0~1000 정규화), 박스, 궤적, 하위 작업 분해, 함수 호출 | 미세조정 불필요. 팔 카메라 이미지만 | **즉시 가능.** 무료 등급 있음. 유료 입력 $1 / 출력 $5 (1M 토큰, 2026년 말까지) | [개요](https://ai.google.dev/gemini-api/docs/robotics-overview), [가격](https://ai.google.dev/gemini-api/docs/pricing) |
| **VLM을 계획기로** (Claude·GPT 비전) | — | 클라우드 | 이미지 + 후보(방 이름·경계·화살표) → 고르기 | 없음 | **가능.** VLMnav는 미세조정 없이 ObjectNav 50.7 % | [VLMnav](https://github.com/Jirl-upenn/VLMnav), [논문](https://arxiv.org/html/2411.05755v1) |

행동을 직접 내는 VLA가 1주 안에 막히는 지점 셋: 3090 Ti 한 장으로 학습 메모리 부족(OpenVLA-OFT·GR00T·openpi),
시연 50회 이상 수집(SmolVLA), 다리 로봇용은 Habitat에 묶임(NaVILA).

## 2. 강화학습 (Isaac Lab, 6족)

| 저장소 | 내용 | 학습 시간 | 우리와의 거리 | 출처 |
| --- | --- | --- | --- | --- |
| chenpeiting/spider | SpiderPi(같은 회사), IK 삼각보행(CPG) 위 PPO 잔차(w=0.1). 높이 지도 교사 → 고유수용 학생(DAgger) → 실물 계단 | 저장소 표기 없음. 선행 논문 약 15 GPU시간 | 구조는 가장 맞음. 공식 ROSpider 보행은 `.so`라 잔차를 얹을 CPG를 torch로 다시 짜야 함. ONNX 언급 없음 | [GitHub](https://github.com/chenpeiting/spider), [arXiv 2412.10628](https://arxiv.org/abs/2412.10628) |
| mliu59/hexapod-rl-sim | Isaac Sim 5.1, 18축, 평지, 4096 환경, 100 Hz 관절 목표, ONNX 포함 | 4070 Ti 약 35분 | 같은 버전, 출발점으로 최적. 험지 미구현 | [GitHub](https://github.com/mliu59/hexapod-rl-sim) |
| Z.O.E. | Isaac Sim 4.5, 험지, 1024 환경, 7,500회 반복. 관측: 중력 방향·각속도·관절·이전 행동 | 표기 없음 | 관측·보상 설계 참고 | [GitHub](https://github.com/Rithwik-Ravi/Z.O.E.-Hexapod-Isaac-Lab-Reinforced-Learning) |
| psu-LiBR | 관절 8개(척추 2 + 다리 6). 험지는 실험 단계 | 표기 없음 | 구조가 다름 | [GitHub](https://github.com/psu-LiBR/IsaacLab-LiBRHexapod) |
| arXiv 2511.03167 | 6족 험지, Isaac Gym | 3090 Ti 약 35시간 | 험지 학습 비용 기준값 | [PDF](https://arxiv.org/pdf/2511.03167) |

- Isaac Lab에 `export_policy_as_onnx`가 있다 ([코드](https://isaac-sim.github.io/IsaacLab/v2.3.0/_modules/isaaclab_rl/rsl_rl/exporter.html)). play가 기본으로 ONNX를 쓰는지는 미확인(문서는 TorchScript `policy.pt`만).
- 평지·약한 험지에서 IMU를 관측하는 정책을 Isaac Sim 영상으로 보이는 것까지는 2~3일. Gazebo 이식(물리 차이), 질량 보정(1.66 → 3.2 kg), 서보 지연 모델은 1주로 안 끝난다.
- 공식 보행만으로 이미 단 40 mm·경사 25°를 넘는다 ([실험-0010](../2-우리가한것/실험-0010-험지보행.md)) — RL로 "더 잘 걷는다"를 1주 안에 보이기 어렵다.

## 3. 다른 팀이 보여 주는 시연 (2025~2026)

| 무엇 | 요지 | 출처 |
| --- | --- | --- |
| PIGEON | 4족 + VLM으로 물건 찾기 | [arXiv 2511.13207](https://arxiv.org/pdf/2511.13207) |
| DoggyBot | 4족 + 그리퍼로 가져오기 | [arXiv 2410.00231](https://arxiv.org/pdf/2410.00231) |
| llm-robot-finder | LLM 에이전트 + Nav2 + YOLO + VLM으로 집 안 물건 찾기. **Jazzy·Gazebo·TB3 집** — 우리와 거의 같은 구성 | [GitHub](https://github.com/ChenJianMing9217/llm-robot-finder) |
| ROSClaw | OpenClaw ↔ ROS 2 안전 검증 계층 | [arXiv 2603.26997](https://arxiv.org/html/2603.26997v1) |

## 4. 의미 프런티어 탐색 — 공개 패키지

| 패키지 | 상태 | 판단 | 출처 |
| --- | --- | --- | --- |
| m-explore-ros2 `explore_lite` | Humble 이상, BSD. Nav2로 프런티어 탐색. `explore/resume` 멈춤·재개, `return_to_init` | 쓴다 (apt에 없음 → 소스 빌드, 2026-10-13 컨테이너에서 확인) | [GitHub](https://github.com/robo-friends/m-explore-ros2) |
| ntnu-arl/detection_vlm | Humble, BSD-3. YOLOE·OpenAI 열린 어휘 검출 → 점구름 3D 박스, 의미 복셀 지도 | 3D LiDAR용. 2D 라이다 + 깊이 점구름 입력은 미확인 | [GitHub](https://github.com/ntnu-arl/detection_vlm) |
| VLFM | MIT, Habitat 전용, ROS 없음, 유지보수 안 함 | 알고리즘(프런티어에 VLM 점수)만 참고 | [GitHub](https://github.com/rai-opensource/vlfm) |
| ConceptGraphs / VLMaps | 오프라인·Habitat 중심 | 발표 때 비교 대상으로만 | [arXiv 2309.16650](https://arxiv.org/abs/2309.16650), [VLMaps](https://vlmaps.github.io) |
| OK-Robot | Stretch + iPhone 스캔 | 해당 없음 | [GitHub](https://github.com/ok-robot/ok-robot) |
| ApexNav | ROS Noetic, Habitat | 해당 없음 | [arXiv 2504.14478](https://arxiv.org/html/2504.14478v3) |

## 5. 공식 위키 11장 (Large AI Model Courses) — 체화 AI 절

공식 위키(Orin 판) 11장을 2026-10-13에 열어 확인했다 ([11장](https://docs.hiwonder.com/projects/ROSpider/en/jetson-orin-nano-version/docs/11_Large_AI_Model_Course.html)).
코드는 우리 사본 `ws_official/src/hiwonder/large_models_examples/`에 있다 ([출처-repositories](출처-repositories.md)).

| 절 | 로봇이 하는 일 | 모델·API | 하드웨어 | 기동 |
| --- | --- | --- | --- | --- |
| 11.1 | LLM(gpt-4o-mini)·음성(whisper-1, tts-1)·VLM(OpenRouter의 Qwen)·에이전트 기초 | OpenAI, OpenRouter, DashScope 언급 | 마이크·스피커 | — |
| 11.2.3 음성 이동 | 깨움말 → "앞으로 가" → 걷고 말로 답함 | 클라우드 ASR + LLM (`llm_model`). 오프라인 모드는 Ollama `qwen3:0.6b` | WonderEcho Pro 또는 6마이크, 스피커 | `large_models_examples llm_control_move.launch.py` |
| 11.2.4 선 추종 | "검은 선 따라가다 장애물 만나면 멈춰" | 같은 음성 파이프라인 + 카메라 | 마이크·카메라 | `llm_visual_patrol.launch.py` |
| 11.2.5 색 추적 | "빨간 물체 추적해" → `color_track('red')` | LLM + 카메라 `/depth_cam/rgb/image_raw` | 마이크·카메라 | `llm_color_track.launch.py` |
| 11.3.3 실시간 인식 | 카메라가 보는 것을 설명 | VLM | 카메라 | `vllm_with_camera.launch.py` |
| 11.3.4 시각 추적 | "흰 옷 입은 사람 따라가" | VLM 검출 + NanoTrack + cmd_vel | 카메라 | `vllm_track.launch.py` |
| **11.3.5 스마트홈 도우미** | 이름 붙인 장소로 가서 조건(문이 닫혔나) 확인·보고 | LLM + VLM + Nav2 지도 `map_01`. 장소는 `vllm_navigation.py`의 `position_dict`(yaml 아님) | 마이크·카메라·Nav2 | `vllm_navigation.launch.py map:=map_01` |
| **11.3.6 지능형 운반** | "빨간 블록을 파란 상자에" — 이동·집기·놓기 | LLM + VLM + 팔 + Nav2. 집기 보정은 `automatic_pick.launch.py debug:=pick\|place` | 마이크·카메라·팔·Nav2 | `vllm_navigation_transport.launch.py map:=map_01` |

11장에 OpenClaw·VLA라는 말은 없다. 키는 `large_models/config.py`에 넣는다 (11.2.1, 11.3.1).

## 상위

[README.md](README.md)
