---
id: ref-rl-locomotion-repos
title: 리서치 — 강화학습 보행 저장소·프레임워크 (Isaac Lab 3.0, mjlab, MuJoCo Playground, 육족·Spot 저장소)
type: reference
status: active
updated: 2026-10-24
tags: [research, rl, locomotion, hexapod]
related: [index-facts, doc-rl-judgement, ref-vla-rl-demo-survey, ref-sim2real-constants, exp-0028]
---

> 저장소·프레임워크 조사 에이전트 조사(2026-10-24, 웹 검색·GitHub API·논문 원문)를 그대로 옮긴 것. 숫자는 출처 링크로 확인할 것. "(미확인)" 표시는 조사자가 확인 못 한 것.

# ROSpider(18-DOF 육족) RL 보행 학습 — 기반 저장소·프레임워크 조사 보고 (2026-10-24)

모든 저장소 메타데이터(라이선스·최근 push·stars)는 GitHub API로 직접 확인했고, 설정값은 해당 저장소의 소스 파일을 읽어 옮겼다. "확인 못 함"이라 쓴 것은 추정하지 않았다.

## 1. Spot / Spot Mini RL 참고

| 저장소 | 라이선스 | 최근 활동 | 내용 |
|---|---|---|---|
| https://github.com/OpenQuadruped/spot_mini_mini | MIT | push 2022-10-05 (README: 2020-11 NDA로 개발 중단), ★948 | PyBullet + **ARS**(`spot_bullet/src/spot_ars.py`). 12-point Bezier 보행을 기본으로 두고 RL이 보행 파라미터를 **변조**(D² Gait Modulation: 지형·링크 질량·발 마찰 랜덤화). 관절 직접 출력 아님. 실기(SpotMicro 개량판, ROS 조이스틱) 검증 GIF 있음. |
| https://github.com/nicrusso7/rex-gym | Apache-2.0 | push 2023-03-24, ★1105 | PyBullet, **PPO 하이브리드 정책**(Bezier IK 컨트롤러 또는 open-loop + 학습 보정). 서보 모델 `model/motor.py`. "실로봇에 추가 튜닝 없이 이전" 주장. |
| Isaac Lab Spot: https://github.com/isaac-sim/IsaacLab `source/isaaclab_tasks/isaaclab_tasks/contrib/velocity/config/spot/` | BSD-3 | 3.0.0 GA 2026-10-20 | 3.0에서 task id는 `IsaacContrib-Velocity-Flat-Spot` (2.x는 `Isaac-Velocity-Flat-Spot-v0`). **평지 전용**, `height_scanner=None`(블라인드). 관측: base_lin_vel/ang_vel/projected_gravity/velocity cmd/joint_pos_rel/joint_vel_rel/last_action (+uniform noise). 행동: `JointPositionActionCfg(scale=0.2, use_default_offset=True)`. sim dt 0.002(500 Hz), decimation 10 → **50 Hz**. 액추에이터: hip `DelayedPDActuatorCfg(effort 45, Kp 60, Kd 1.5, min_delay 0, max_delay 4 physics step = 0–8 ms)`, knee `RemotizedPDActuatorCfg`(각도별 토크 상한 테이블). 랜덤화: 재질·질량·push·외력. NVIDIA 블로그(https://developer.nvidia.com/blog/closing-the-sim-to-real-gap-training-spot-quadruped-locomotion-with-nvidia-isaac-lab/): 4096 env × 15,000 iter ≈ **RTX 4090에서 4시간**(85–95k FPS), MLP [512,256,128], rsl_rl PPO, **Jetson AGX Orin에 ONNX(onnxruntime)로 배포**, 실기 검증은 The AI Institute가 수행. 실기 접근에는 유료 Spot RL Researcher Kit 필요. |
| MuJoCo Playground Spot | Apache-2.0 | push 2026-10-23 | `SpotFlatTerrainJoystick`, `SpotGetup`, `SpotJoystickGaitTracking` 등록. 평지뿐. |

## 2. 육족 전용 RL 저장소

**가장 직접적인 참고 (같은 Hiwonder 18-DOF, 실기 계단 등반):**
- https://github.com/chenpeiting/spider — 라이선스 **없음**, push 2026-09-29, ★1. **Hiwonder SpiderPi 18-DOF(LX-224 버스 서보, MPU6050)**, Isaac Lab 확장 템플릿 + **skrl PPO**. `joint target = CPG(phase) + 0.1·π(obs)` 잔차 구조(IK 기반 tripod/wave CPG, GPU 벡터화). 지형: 평지·random rough·계단(일방향 계단 커스텀). **height-scan 교사 → 고유수용 학생(23-D 관측+히스토리) DAgger 증류** 후 실기 배포(`deploy_student.py`, Arduino + PC 호스트). 실기 계단 등반 GIF, ARIS 2026 논문. 라이선스가 없으니 코드 재사용은 저자 동의 필요 — 구조만 참고하는 것이 안전.

**Isaac Lab 18-DOF 육족 (관절 위치 목표 직접 출력):**
- https://github.com/Rithwik-Ravi/Z.O.E.-Hexapod-Isaac-Lab-Reinforced-Learning — LICENSE 파일 없음(README는 BSD-3 표기), push 2026-10-04. Isaac Sim 4.5, rsl_rl PPO, **ST3215 서보** 대상, Implicit PD Kp 15/Kd 1.5, "정확히 발 3개 접지" tripod 벌점, `HfRandomUniformTerrainCfg`, 45k steps/s, 7,500+ iter. 실기 결과 없음.
- https://github.com/riderman10000/hexapod-reinforcement-learning-isaac — 라이선스 없음, push 2026-09-25. **Isaac Lab 2.3.2 / Isaac Sim 5.1.0**, direct env, 관측 70-D, 위치 목표 행동, URDF→USD 포함. `rsl-rl-lib==5.0.1` 핀 주의 메모 유용.
- https://github.com/ShauryaSen/hexapod-locomotion — 라이선스 없음, push 2026-10-23. **Isaac Lab 3.0**. 핵심 결론: **"PPO from scratch는 서기만 배우고 걷지 못함(육족은 정지가 안정이라 탐색이 보행을 못 찾음)" → 스크립트 tripod 보행을 BC+DAgger로 복제한 뒤 PPO 미세조정**하면 0.12 m/s 보행. 충돌체 153 mesh → 19 primitive로 2.4–4.5× 가속. Cornell hexapod-cupi(18모터 7.47 kg, push 2026-10-23)와 연계.
- https://github.com/psu-LiBR/IsaacLab-LiBRHexapod — BSD-3, push 2026-10-13. Isaac Lab 포크(Isaac Sim 5.1)이나 로봇은 **8관절**(척추 2 + 다리 6, Dynamixel XL430) → 모델은 안 맞고, "800 iter 모방 워밍업(사인 tripod) → RL" 2단계 학습과 비대칭 actor-critic 패턴만 참고.

**MuJoCo/MJX 육족:**
- https://github.com/seoneum/hexapod-residual-rl-mjx — 라이선스 없음, push 2026-09-05. MJX + **Brax PPO**, 고전 tripod 제어기 + **Cartesian 잔차**(행동 24-D: 발 XYZ 18 + 몸체 6; 관측 113-D), 지형 커리큘럼에 계단 포함. 실기 미검증. 한국어 문서.
- https://github.com/Eth4ck1e/hexapod-ai — MIT(README), push 2026-06-21. PhantomX MJCF, PPO 잔차가 스크립트 tripod를 점차 대체해 18 관절 목표 전부 출력. ESP32-S3 목표, CPU 학습.
- https://github.com/Manaro-Alpha/Yuna_MoCap_gym — 라이선스 비표준, push 2023-09-28. legged_gym 기반 Isaac Gym Preview 3, CPG mocap 모방 PPO. 구식.

**논문(코드 없음):**
- arXiv 2511.03167 (motion-prior 육족, Isaac Gym 4096 env): 25.5 kg·높이 30 cm 육족, 50 Hz, 행동 = 18-D 관절 위치 오프셋, actor는 고유수용만(critic에 187 높이점), **RTX 3090 Ti에서 약 35시간**, 실기 계단 3–20 cm·경사 5–30°. DR: 강성·감쇠 0.8–1.2×, 관절 오프셋, 링크질량 0.9–1.1×, 페이로드 0–5 kg, 마찰 0.1–2.5, 모터세기 0.8–1.2.
- arXiv 2412.10628 (Berkeley, 깊이카메라 육족, Isaac Gym 교사-학생, 관절 피드백 없는 저가 하드웨어에 배포) — 코드 없음. Azayev & Zimmermann 2020(MuJoCo 블라인드 육족) — 공개 코드 못 찾음. KAIST include_hexapod(SpiderPi) 링크는 404.

## 3. 프레임워크

### Isaac Lab (https://github.com/isaac-sim/IsaacLab, BSD-3 / mimic은 Apache-2.0, push 2026-10-23)
- **버전 짝(README 표)**: `release/3.0.0`·`main` ↔ Isaac Sim **6.2**; `v3.0.0-EA` ↔ **6.1**; `v3.0.0-beta2` ↔ 6.0; `v2.3.x` ↔ 4.5/5.0/5.1; `v2.2.x` ↔ 4.5/5.0. 팀의 Isaac Sim 6.1이면 **v3.0.0-EA 태그**만 공식 짝. 3.0 GA는 Python 3.12, PyTorch 2.11/CUDA 13.0, Newton 1.6.1, **RSL-RL 5.5.1** 대상. **Kit-less Newton(MuJoCo-Warp) 백엔드로 Isaac Sim 없이도 학습 가능**(`physics=newton_mjwarp`); 단 PhysX/RTX/ROS 브리지/GUI 임포터는 Isaac Sim 필요.
- 3.0에서 task 경로 이동: `isaaclab_tasks/core/velocity/velocity_env_cfg.py`, `isaaclab_tasks/contrib/velocity/config/{a1,anymal_b,anymal_c,digit,go1,spot}`.
- 지형(`isaaclab/terrains/config/rough.py` `ROUGH_TERRAINS_CFG`): 8×8 m 타일 10행×20열, `pyramid_stairs`/`pyramid_stairs_inv` **step_height_range (0.05, 0.23) m, step_width 0.3**, boxes 0.05–0.2, random_rough 0.02–0.10, 경사 0–0.4. 행 = 커리큘럼 레벨.
- 기본 velocity env: dt 0.005, decimation 4(50 Hz), 행동 scale 0.5, **관측에 height_scan 포함(기본 Rough task는 블라인드가 아님)** → 블라인드로 하려면 Spot 설정처럼 `height_scanner=None`+관측 제거, 또는 교사-학생.
- 액추에이터(문서 `concepts/actuators`): Implicit PD, IdealPD(±effort 클립), **DelayedPD(min/max_delay)**, DCMotor(토크-속도 포락선), ActuatorNetMLP/LSTM(TorchScript). 위치 목표 + 토크·속도 한계 지원됨.
- URDF→USD: `scripts/tools/convert_urdf.py --merge_joints`(`<gazebo>`/`<transmission>` 태그 제거 필요, 드라이브 gain·target type 지정).
- 정책 내보내기: `isaaclab_rl/rsl_rl/exporter.py` `export_policy_as_jit` / `export_policy_as_onnx`(play.py에서 호출).
- 자원: 공식 벤치마크(v2.3.2 문서) `Isaac-Velocity-Rough-G1-v0` 4096 env **VRAM 6.1 GB**, RTX 4090 학습 82k FPS. Spot 평지 4096 env 15k iter ≈ 4090에서 4 h(위). Rudin 2022(legged_gym)는 4096 로봇 VRAM 6 GB(렌더 없음). → 24 GB면 충분.
- 주의: Isaac Sim 5.1/6.x 요구사양 표의 "최소 GPU"가 **RTX 4080 16 GB**로 바뀜(3090 Ti는 표에 없음; Ampere는 실사용 보고 다수지만 공식 표 밖). 6.x는 드라이버 595 계열.

### legged_gym + rsl_rl (ETH)
- https://github.com/leggedrobotics/legged_gym — BSD-3, push 2025-05-29, ★3154. **Isaac Gym Preview 3/4 필요(NVIDIA가 deprecated, Preview 4만 아카이브, Python 3.6–3.8)**. README: "모든 환경을 Isaac Lab으로 이전, 이 저장소는 제한 지원". 기본: 4096 env, 관측 235(높이점 187 포함), `control_type='P'`, action_scale 0.5, decimation 4, friction [0.5,1.25], push 15 s마다 1 m/s, ANYmal actuator net 포함. 지형 `utils/terrain.py`: `step_height = 0.05 + 0.18·difficulty`(0.05–0.23 m), step_width 0.31, slope 0.4·difficulty, 비율 [smooth 0.1, rough 0.1, stairs up 0.35, down 0.25, discrete 0.2].
- https://github.com/leggedrobotics/rsl_rl — BSD-3, push 2026-10-12, v5.5.1(2026-09-09), PyPI `rsl-rl-lib`. Isaac Lab·legged_gym·mjlab·MuJoCo Playground이 공용.
- 논문(Rudin 2022, RTX A6000): 평지 <4분, 거친 지형 <20분(1500 update), ANYmal 0.2 m 계단 시뮬 ~100%(운동학 한계 근처).

### MuJoCo Playground / MJX (https://github.com/google-deepmind/mujoco_playground, Apache-2.0, push 2026-10-23, v0.2.0 2026-03-16)
- Go1: `JoystickFlatTerrain`, `JoystickRoughTerrain`(Perlin heightfield), Getup, Handstand; Barkour; Spot. **계단 task 미등록**(`go1/xmls/scene_mjx_feetonly_stairs.xml` 파일만 존재).
- Go1 설정: ctrl_dt 0.02(50 Hz), sim_dt 0.004, **Kp 35 / Kd 0.5**, action_scale 0.5, 행동 = default pose + scale·a. DR(`go1/randomize.py`): 바닥 마찰 U(0.4,1.0), frictionloss ×U(0.9,1.1), armature ×U(1.0,1.05), COM ±0.05 m, 링크질량 ×U(0.9,1.1), 몸통 +U(−1,1) kg, 관절 영점 ±0.05 rad.
- 논문(arXiv 2502.08844): Go1 평지 **2× RTX 4090에서 5분 이내**; A100 PPO 처리량 Go1 flat 417k / rough 291k steps/s; 실기는 **ONNX Runtime 50 Hz**, C++ ros2-control. Brax PPO 또는 rsl_rl(`train-rsl-ppo`) 선택 가능. MuJoCo 위치 액추에이터(kp/kv + forcerange) → 위치제어+토크한계 가능. **Ampere(30xx)는 TF32 때문에 `JAX_DEFAULT_MATMUL_PRECISION=highest` 필요**(README 명시).
- 관련: https://github.com/mujocolab/mjlab — Apache-2.0, push 2026-10-21, ★3258. Isaac Lab manager API + MuJoCo-Warp, rsl_rl, `terrains/config.py`에 ROUGH/STAIRS 프리셋(pyramid_stairs step_height 0.0–0.2). Isaac Sim 불필요.

### Genesis (https://github.com/Genesis-Embodied-AI/Genesis, Apache-2.0, push 2026-10-23, v1.4.5)
- Go2 예제(`examples/locomotion`): 4096 env, `rsl-rl-lib>=5.0.0`, 관측 45-D, 행동 잔차 scale 0.25, dt 0.02(50 Hz), kp 20/kd 0.5, **1-step 액추에이션 지연(~20 ms)** 모델링. 문서가 "데모용, 완전한 파이프라인 아님"이라 명시, 학습 시간·GPU 미기재. 지형 morph에 `pyramid_stairs_terrain`, `stairs_terrain` 등 있음. "4090에서 26초" 등 속도 주장은 개발자 발표치이며 외부 비판(벤치마크 설정 편향) 존재.

## 4. 저가 위치제어 서보 sim-to-real 요소

- **지연·PD 모델**: Isaac Lab `DelayedPDActuatorCfg`(Spot 0–8 ms), Genesis 1-step 지연, ger01d opencat-gym의 "데이터 전송 지연 시뮬레이션" step. 2511.03167 DR 표(위) 는 육족에 바로 쓸 만한 범위.
- **서보 식별 → MuJoCo 파라미터**: Open Duck Mini(https://github.com/apirrone/Open_Duck_Mini, Apache-2.0, push 2026-01-31, ★4407)는 **Feetech STS3215** 서보를 Rhoban **BAM**(https://github.com/Rhoban/bam, `params/feetech_sts3215_7_4V`)으로 식별해 kp/damping/frictionloss/armature로 내보내고, MuJoCo Playground 기반 Open_Duck_Playground(`flat_terrain_backlash` task, `export_onnx.py`)로 학습 후 **Raspberry Pi Zero 2W에서 ONNX 50 Hz**(`Open_Duck_Mini_Runtime/scripts/v2_rl_walk_mujoco.py`, `control_freq=50`, `OnnxInfer`) 구동. usb-serial `latency_timer=1` udev 설정 포함. → Pi 5보다 훨씬 약한 보드에서 50 Hz가 되므로 Pi 5의 MLP 추론은 병목이 아니라고 볼 수 있음(단 **Pi 5 ms 실측치는 어디서도 못 찾음** — 직접 재야 함).
- **Pupper v3**(https://github.com/Nate711/pupperv3-monorepo GPL-3.0, https://github.com/Nate711/pupperv3-mjx GPL-3.0): MJX 학습, **Raspberry Pi 5** 이미지, https://github.com/G-Levine/neural_controller(MIT)로 ros2_control + RTNeural 실시간 추론(Torch의 지터 회피 목적).
- **Petoi Bittle**: https://github.com/ger01d/opencat-gym(MIT, 2024-02-04) PyBullet+SB3 PPO, 관측 = 30-step 관절 히스토리+쿼터니언+자이로, 행동 = 관절각 증분; https://github.com/ger01d/opencat-gym-sim2real(MIT, 2025-01-05) 시리얼로 BiBoard 배포, "highly experimental". 포럼: 2×256 MLP, 지연이 보행 품질 제한. arXiv 2402.13201: Bittle Isaac Gym, 서보 엔코더 없음이 모방 보상에 문제.
- **내보내기**: Isaac Lab exporter(JIT/ONNX), Playground/Open Duck ONNX, kinfer(https://github.com/kscalelabs/kinfer, MIT) Rust ONNX 런타임.

## 5. 계단 등반 (지형 파라미터)

| 출처 | 계단 설정 | 비고 |
|---|---|---|
| legged_gym `terrain.py` | 높이 0.05→0.23 m(난이도 선형), 폭 0.31 m, 피라미드 | ANYmal C: 0.2 m가 운동학 한계 근처(Rudin) |
| Isaac Lab `ROUGH_TERRAINS_CFG` | 0.05–0.23 m, 폭 0.3, 정/역 피라미드 각 20 % | 기본 task는 height_scan 포함 |
| mjlab STAIRS 프리셋 | 0.0–0.2 m | |
| arXiv 2511.03167 육족(높이 30 cm) | 실기 3–20 cm | 몸높이 대비 최대 ~2/3 |
| chenpeiting/spider SpiderPi | 실기 계단 등반(높이 미기재) | 교사-학생 |
| arXiv 2602.14473 / 2602.03087 | Go2를 Isaac Lab 피라미드 계단으로 1단계 학습 후 실제 계단 | |
| https://github.com/Improbable-AI/walk-these-ways (비표준 라이선스, 2024-06) | Go1, 기본 설정 VRAM ~12 GB | |
| https://github.com/unitreerobotics/unitree_rl_lab (Apache-2.0, 2026-05) | Isaac Lab 2.3/Isaac Sim 5.1 Go2 rough, 10×20 패치, MuJoCo sim2sim → 실기 | 배포 파이프라인 참고 |

ROSpider 다리 길이·발끝 높이는 미확인(AGENTS.md 4절)이므로 계단 높이는 **실측 후** 0.02 m부터 커리큘럼으로 올리는 식으로 잡아야 함(값 제안 안 함).

## 팀 권고

**선택: Isaac Lab + rsl_rl PPO** (Isaac Sim 6.1 유지 시 `v3.0.0-EA`, 6.2로 올리면 `release/3.0.0`; Isaac Sim 설치 상태가 불확실하면 **kit-less Newton 백엔드**로 먼저 돌려보고, URDF→USD 변환만 Isaac Sim이 필요하면 그때 Docker).
이유: (1) 공식 URDF가 있고 변환기·액추에이터 지연 모델·계단 커리큘럼·ONNX 내보내기가 한 프레임워크에 다 있음, (2) 같은 Hiwonder 18-DOF 육족으로 실기 계단 등반까지 간 선례(chenpeiting/spider)가 Isaac Lab, (3) 24 GB면 4096 env rough가 6 GB 수준이라 여유, (4) Spot 평지 4 h/4090 기준으로 3090 Ti에서 평지 수 시간·거친 지형 하루 안팎 예상(2511.03167은 35 h/3090 Ti — 상한 참고).

**구조 권고**: 처음부터 PPO로 걷게 하지 말 것(ShauryaSen, psu-LiBR, chenpeiting 모두 선행 보행을 씀). 기존 공식 tripod 보행(ws_official)을 CPG/스크립트 prior로 두고 **잔차 PPO** 또는 **모방 워밍업 → PPO**. 교사(height_scan)→학생(고유수용+히스토리) 증류로 블라인드 정책. 액추에이터는 `DelayedPDActuatorCfg` + 서보 식별(BAM 방식) 값, DR은 2511.03167 표 범위.

**대안**: 빠른 반복·설치 단순성이 더 중요하면 **mjlab**(Isaac Lab API 그대로, 계단 프리셋 있음, Isaac Sim 불필요) 또는 MuJoCo Playground(Open Duck처럼 저가 서보 실기 선례 있으나 계단 task 없음). 둘 다 rsl_rl 호환이라 나중에 옮기기 쉬움.

**주요 리스크**
1. Isaac Sim 5.1/6.x 공식 최소 GPU가 RTX 4080(3090 Ti 표 밖) — 설치 전 실제 구동 확인. 6.x는 드라이버 595 계열.
2. Isaac Lab 3.0 breaking change(task 경로 이동, Python 3.12, rsl-rl 5.5.1) — 외부 육족 저장소 대부분 2.3.x/Isaac Sim 5.1 기준이라 포팅 필요.
3. 서보 모델: LX 계열 버스 서보는 토크·전류 피드백 없음 → PD 게인·지연·backlash 식별 없이는 sim-to-real 실패 확률 높음(Lund Spot 논문도 관절 추종 갭 보고).
4. 18 서보 위치 읽기 50 Hz 버스 대역폭과 Pi 5 루프 지터 — 실측치 없음, 직접 측정 필요.
5. 참고 육족 저장소 대부분 라이선스 없음(spider, riderman, ShauryaSen) → 코드 복사 금지, 구조만 참고.
6. legged_gym은 Isaac Gym 종료로 신규 채택 비권장.
