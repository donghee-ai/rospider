---
id: ref-rl-locomotion-papers
title: 리서치 — 다리 로봇 강화학습 보행 문헌 (험지·계단·육족·저가 서보 sim-to-real)
type: reference
status: active
updated: 2026-10-24
tags: [research, rl, locomotion, hexapod]
related: [index-facts, doc-rl-judgement, ref-vla-rl-demo-survey, ref-sim2real-constants, exp-0028]
---

> 문헌 조사 에이전트 조사(2026-10-24, 웹 검색·GitHub API·논문 원문)를 그대로 옮긴 것. 숫자는 출처 링크로 확인할 것. "(미확인)" 표시는 조사자가 확인 못 한 것.

# ROSpider 18-DOF 헥사포드 RL 보행 — 문헌 조사 보고

대상: Hiwonder ROSpider(6×3 버스 서보, 위치 제어, ~3 kg, 다리 ~0.2 m, IMU+관절 위치 피드백만, 접촉 센서 없음, RPi 5). 목표: 블라인드 험지 보행 + 높은 단/계단 오르기, RTX 3090 Ti 1장 학습.
검색: 표준 모드 → 부족한 곳 확장 모드. 각 항목은 제목·저자·연도·출처·링크·이 팀에 의미 있는 2–4줄. 확인 못 한 숫자는 "(미확인)"으로 표시.

---

## 1. 험지 다리 RL의 기초 (quadruped)

**Learning Quadrupedal Locomotion over Challenging Terrain** — Lee, Hwangbo, Wellhausen, Koltun, Hutter. Science Robotics 5(47) 2020. arXiv:2010.11251 — https://arxiv.org/abs/2010.11251
- 블라인드(고유수용 감각만). 교사(privileged: 발 주변 9점 높이, 접촉 상태/힘, 허벅지·정강이 접촉, 마찰, 외란)→학생(TCN, 고유수용 이력 N=100 step ≈ 2 s) 증류.
- 행동 = 다리 주파수 + 발 위치 잔차(foot trajectory generator, 기본 1.25 Hz, 발 높이 0.2 m) → IK → 관절 PD. **"손 설계 보행 + 잔차"의 원조**.
- 지형 커리큘럼: hills/steps/stairs, 파티클 필터로 traversability 0.5–0.9 구간 유지. Steps 0.05–0.3, stairs 0.02–0.2 (m 단위로 추정, 표 단위 오기).
- 보상: 속도 추종, 자세 안정, 발 클리어런스, 몸체 충돌, 타깃 평활, 토크. 액추에이터 네트워크 입력 = 위치오차·속도의 t, t−0.01, t−0.02.

**Learning Robust Perceptive Locomotion for Quadrupedal Robots in the Wild** — Miki, Lee, Hwangbo, Wellhausen, Koltun, Hutter. Science Robotics 7(62) 2022. arXiv:2201.08117 — https://arxiv.org/abs/2201.08117
- 위 구조에 높이맵을 더하고, belief encoder(GRU)가 외수용 정보 신뢰도를 스스로 조절. 정책 50 Hz. 카메라를 나중에 붙일 때의 참고 구조(지금은 블라인드이므로 2순위).

**Learning to Walk in Minutes Using Massively Parallel Deep RL** — Rudin, Hoeller, Reist, Hutter. CoRL 2021 (PMLR 164, 2022). arXiv:2109.11978 — https://proceedings.mlr.press/v164/rudin22a.html , 코드 legged_gym
- 수천 env 병렬 PPO, ANYmal 험지 정책 약 20분. **3090 Ti 1장으로 충분히 재현 가능한 규모**.
- legged_gym 코드 기준(직접 확인): 정책 50 Hz(dt 0.005×decimation 4), 행동 = default + 0.5×action(위치 타깃), 지형 비율 smooth slope 0.1 / rough slope 0.1 / stairs up 0.35 / stairs down 0.25 / discrete 0.2, 10 level × 20 col, 난이도 d=i/rows.
  - 계단 step_height = 0.05 + 0.18·d (최대 0.23 m), discrete 장애물 높이 0.05 + 0.2·d, 경사 0.4·d, stepping stones 1.5·(1.05−d), 랜덤 요철 ±0.05 m 고정.
  - 관측 노이즈 스케일: dof_pos 0.01 rad, dof_vel 1.5 rad/s, ang_vel 0.2, gravity 0.05, lin_vel 0.1, height 0.1. 마찰 [0.5, 1.25], 15 s마다 push 1 m/s.
  - 보상: tracking_lin_vel 1.0, tracking_ang_vel 0.5, lin_vel_z −2, ang_vel_xy −0.05, torques −1e−5, dof_acc −2.5e−7, feet_air_time 1.0, collision −1, action_rate −0.01, only_positive_rewards.

**RMA: Rapid Motor Adaptation for Legged Robots** — Kumar, Fu, Pathak, Malik. RSS 2021. arXiv:2107.04034 — https://arxiv.org/abs/2107.04034
- 블라인드 A1. 1단계: privileged 환경 인자(마찰, 질량, 지형 등 17-D)를 latent z로 인코딩해 base policy 학습. 2단계: 최근 상태-행동 이력(50 step, 정책 100 Hz — 숫자는 기억 기준, 미확인)으로 z를 회귀하는 adaptation module. 하이킹 길 계단 내려가기 70%.
- Lee식 TCN 증류와 더불어, **접촉센서 없는 로봇의 표준 "암묵적 지형 추정"** 방법.

**Walk These Ways: Tuning Robot Control for Generalization with Multiplicity of Behavior** — Margolis, Agrawal. CoRL 2022. arXiv:2212.03238 — https://arxiv.org/abs/2212.03238
- Go1, 50 Hz. 보행 위상·주파수·발 높이·몸 높이 등 "행동 파라미터"를 명령으로 관측에 넣고 한 정책이 여러 보행을 냄. 시뮬에서 **20 ms 지연을 상수 행동 지연**으로 넣고 액추에이터 네트워크 사용. 위상 클록 입력 + 발 접촉 스케줄 보상이 헥사포드 tripod 보상 설계의 좋은 본보기.

**공통 설계 요소**: 관측 = 투영 중력(또는 자세) + 각속도 + 명령 + 관절 위치/속도 + 직전 행동(+ 이력); 행동 = 관절 위치 타깃(default + 스케일×a) 또는 발 궤적 잔차; 보상 = 속도 추종(지수형) + 평활/에너지 페널티 + 발 체공/클리어런스 + 충돌; 교사-학생 또는 RMA 증류; 50 Hz 정책.

---

## 2. 계단·단 오르기 (달성 단 높이 / 다리 길이)

**Blind Bipedal Stair Traversal via Sim-to-Real RL** — Siekmann, Green, Warila, Fern, Hurst. RSS 2021. arXiv:2105.08328 — https://arxiv.org/abs/2105.08328
- Cassie 블라인드. 평지 프레임워크에 **계단 지형 무작위화만 추가, 보상은 그대로** (rise 10–21 cm, run 24–30 cm, 1–8단). LSTM(128×2) 정책 40 Hz(37–42 Hz로 실행 주기 무작위화). 실외 계단 오르기 80%, 내리기 100%.
- DR: 관절 댐핑 0.5–3.5×, 질량 0.5–1.7×, 마찰 0.5–1.1, 인코더 오프셋 ±0.05 rad. **"보상 안 바꾸고 지형만"이 통한다는 핵심 증거**. 단 높이/다리 길이 ≈ 0.2(Cassie 다리 ~1 m).

**Reinforcement Learning for Blind Stair Climbing with Legged and Wheeled-Legged Robots** — Chamorro, Klemm, de la Iglesia Valls, Pal, Siegwart. arXiv 2024. arXiv:2402.06143 — https://arxiv.org/abs/2402.06143
- 블라인드, 비대칭 actor-critic(critic만 privileged). 속도 명령 대신 **위치(목표점) 기반 보상**이 계단에 중요하다고 주장. "계단 모드" bool 입력. Ascento 실기 15 cm.

**Robot Parkour Learning** — Zhuang et al. CoRL 2023 (oral). arXiv:2309.05665 — https://arxiv.org/abs/2309.05665
- 저가 Go1/A1, 깊이 카메라. 0.40 m 장애물 오르기(로봇 높이의 1.53×), 0.6 m 갭. 소프트 제약 → 하드 제약으로 바꾸는 2단 RL + DAgger 증류.

**Extreme Parkour with Legged Robots** — Cheng, Shi, Agarwal, Pathak. ICRA 2024. arXiv:2309.14341 — https://arxiv.org/abs/2309.14341
- A1(고관절 높이 26 cm)으로 0.5 m 박스(≈2×). 50 Hz 정책, 깊이 10 Hz. 보상: 웨이포인트 방향 속도 내적, **지형 모서리 5 cm 이내 발 접촉 페널티**(계단 모서리 밟기 억제에 유용). 고유수용 지연 16 ms 고정, 깊이 지연 80 ms 고정.

**ANYmal Parkour: Learning Agile Navigation for Quadrupedal Robots** — Hoeller, Rudin, Sako, Hutter. Science Robotics 9(88) 2024. arXiv:2306.14874 — https://arxiv.org/abs/2306.14874
- 스킬(걷기/점프/오르기/내리기/웅크리기)별 정책 + 상위 선택 정책. 걷기 스킬 계단 0.25 m, 경사 40°; 오르기 1 m 박스(ANYmal D, 55 kg). 보행 50 Hz, 내비 5 Hz. 큰 로봇·LiDAR 기반이라 직접 적용은 어렵고 "스킬 분리" 구조만 참고.

**DTC: Deep Tracking Control** — Jenelten, He, Farshidian, Hutter. Science Robotics 9(86) 2024. arXiv:2309.15462 — https://arxiv.org/abs/2309.15462
- 모델 기반 발 디딤 계획 + RL 추종. 발 디딤이 희소한 지형(징검다리)에 강함. 참고만.

**A Learning Framework for Diverse Legged Robot Locomotion Using Barrier-Based Style Rewards** — Kim, Lee, Park(KAIST). ICRA 2025. arXiv:2409.15780 — https://arxiv.org/abs/2409.15780
- 완화된 로그 배리어 함수로 보행 스타일(위상, 발 클리어런스, 관절 자세, 몸 높이)을 소프트 제약으로 부여. HOUND 58 cm / HOUND2 67 cm 단 오르기. **tripod 위상 사전정보를 "보상 벽"으로 거는 방법**의 좋은 참고.

**APEX: Learning Adaptive High-Platform Traversal for Humanoid Robots** — Wang et al. arXiv 2026. arXiv:2602.11143 — https://arxiv.org/abs/2602.11143
- G1 휴머노이드로 0.8 m(다리 길이의 114%) 플랫폼. "ratchet progress reward"(최고 진행도 갱신만 보상). 다리보다 높은 단은 점프가 아니라 "기어오르기" 스킬이어야 한다는 결론 — 헥사포드에도 동일.

**"Learning to climb high steps"라는 제목의 논문은 검색으로 찾지 못함.** 소형 로봇 고단 오르기에 가장 가까운 것은 아래 3절의 Qu 2024(SpiderPi 18 cm) 와 Zang 2023(joist 15–20 cm).

달성 비율 요약(단 높이 / 다리 길이 또는 몸 높이): Siekmann ≈0.2(다리), Chamorro Ascento 15 cm, Rudin 커리큘럼 최대 0.23 m(ANYmal 다리 ~0.5 m → ≈0.45), Zhuang 1.53×몸높이, Cheng ≈2×고관절높이, Hoeller 1 m(오르기), APEX 1.14×다리, Qu(헥사포드, 비전) 18 cm/서있는 높이 37 cm.

---

## 3. 헥사포드·다족 RL

**Blind Hexapod Locomotion in Complex Terrain with Gait Adaptation Using Deep RL and Classification** — Azayev, Zimmerman. J. Intelligent & Robotic Systems 99:659–671, 2020. DOI 10.1007/s10846-020-01162-8 — https://doi.org/10.1007/s10846-020-01162-8
- 18-DOF 헥사포드, MuJoCo. 지형별 전문가 정책(PPO)을 따로 학습하고 **RNN 지형 분류기(상태 이력)**가 전환. 외수용 센서 없음. 접촉·마찰·액추에이터 특성 변화로 강건성 평가.
- **코드 저장소는 찾지 못함**(GitHub silverjoda 프로필 현재 공개 저장소 0, "nexabots" 검색 무관). 같은 18-DOF 모델은 arXiv:2206.06796(Open-Ended Learning…)이 재사용. 저자 CTU 박사논문(2022) 및 지도 학사논문 "Learning a Structured Locomotion Algorithm for Hexapod Robots"(Hronovský, https://dspace.cvut.cz/handle/10467/100878)이 "구조화된 보행 생성기 파라미터를 학습"하는 쪽으로 발전.

**Versatile Locomotion Skills for Hexapod Robots** — Qu, Li, Zakhor, Yu, Zhang. IROS 2024. arXiv:2412.10628 — https://arxiv.org/abs/2412.10628  ★가장 직접적 선행 연구
- **Hiwonder SpiderPi**(≈$600, 18서보, "실시간 관절 피드백 없음", RPi 탑재, 서있는 높이 37 cm). Isaac Gym, RTX TITAN 1장. 계단/장애물 회피/밑으로 기기.
- 교사(높이맵+관절 피드백) → 학생(깊이 320×240 + T265 VIO 자세만) 증류. 행동 = 18 관절 각도 타깃(−120°~120°).
- 계단 커리큘럼: **riser 4.5 → 18 cm, tread 30 → 18 cm**. 실기 3개 건물 계단 오르기 6.0/7, 7/7, 7.6/8. 보상: 전진속도(클립), 횡편차(계단에서 10배 가중), 헤딩, 충돌, 발끝 높이, action rate/magnitude, 토크, 관절 가속, 관절 한계. 동역학 DR은 기술 없음.
- 의미: 같은 회사 같은 급 서보·같은 다리 구조로 18 cm 단이 됐다 → ROSpider(다리 ~0.2 m)라면 **≈0.9 L**. 단, 비전 사용.

**Perceptive Hexapod Legged Locomotion for Climbing Joist Environments** — Zang, Zakhor. UC Berkeley EECS-2023-89, 2023 — https://www2.eecs.berkeley.edu/Pubs/TechRpts/2023/EECS-2023-89.html
- SpiderPi, 다락 joist(6–8 in ≈ 15–20 cm, 16 in 간격) 넘기, 동일한 2단 증류. "거의 100%", 제조사 컨트롤러·무비전 모델보다 우위.

**Learning to Walk: Legged Hexapod Locomotion from Simulation to the Real World** — Kawawa-Beaudan(지도 Zakhor). UC Berkeley EECS-2022-146, 2022 — https://www2.eecs.berkeley.edu/Pubs/TechRpts/2022/EECS-2022-146.html
- PyBullet → Isaac Gym. **motion prior(보행 사전) 유무 비교: 둘 다 joist를 넘음.** 저가 하드웨어용 sim-to-real 기법 제안. 로봇은 명시 없으나 후속 두 편이 SpiderPi.

**Deep Reinforcement Learning Control of a Hexapod Robot** — Kim, Choi, Choi, Yoon, Choi. Actuators 15(1):33, 2026. DOI 10.3390/act15010033 — https://doi.org/10.3390/act15010033
- 18 Dynamixel 헥사포드, Isaac Gym PPO, **IK 보행 생성기의 관절각을 "감쇠하는 모방 사전(decaying action prior)"**으로 넣어 토크 정책 학습 → 험지 단계에서 모방항 제거. 50 Hz, Jetson Nano(TensorRT). 실기 몸통 진동 21% 감소.
- 의미: 보행 사전은 초기 학습을 돕고, 나중에 떼면 지형 적응성이 산다.

**Imitation-Enhanced RL With Privileged Smooth Transition for Hexapod Locomotion** — Zhang, Liu, Ding, … Pajarinen. IEEE RA-L 10(1):350–357, 2025. DOI 10.1109/LRA.2024.3497754 (초록 미열람, 제목·메타데이터만 확인)
- 모방 보상 + privileged 정보 기반 부드러운 전환. 헥사포드에 "모방 + 특권 증류" 조합 사례.

**Terrain-adaptive Central Pattern Generators with RL for Hexapod Locomotion** — Yang, Gao, Li. arXiv 2023. arXiv:2310.07744 — https://arxiv.org/abs/2310.07744
- Isaac Gym 4096 env PPO. CPG가 기본 보행, RL이 **CPG 매핑 함수 파라미터**를 조정. 수렴 속도·보상 설계 단순성에서 우위 주장. 시뮬만.

**Combined RL and CPG Algorithm to Generate Terrain-Adaptive Gait of Hexapod Robots** — Li, Wei, Qiu. Actuators 12(4):157, 2023. DOI 10.3390/act12040157
- CPG로 행동 공간 축소, 내부 센서 의존 감소. 시뮬에서 전통 CPG보다 매끄러움. 시뮬만.

**Adaptive Locomotion Control of a Hexapod Robot via Bio-Inspired Learning** — Ouyang, Chi, Pang, Liang, Ren. Frontiers in Neurorobotics 15, 2021. DOI 10.3389/fnbot.2021.627157
- **AX-12 ×18, 2 kg 실기**. 2층 Hopf CPG, DDPG가 다리층 진폭·위상 2개만 학습. 실기 속도는 시뮬의 1/2~2/3(평지 13 cm/s). 소형 서보 헥사포드 실기 사례이나 학습량이 작음.

**Bio-Inspired CPG Modulation via Proprioceptive DRL for Adaptive Hexapod Locomotion Across Terrain Transitions** — Biomimetics 11(8):570, 2026. DOI 10.3390/biomimetics11080570 (접근 차단, 메타데이터만)

**CPG-RL: Learning Central Pattern Generators for Quadruped Locomotion** — Bellegarda, Ijspeert. RA-L 2022. arXiv:2211.00458 — https://arxiv.org/abs/2211.00458 ; 후속 Visual CPG-RL ICRA 2024 arXiv:2212.14400
- 정책이 Hopf 진동자의 진폭·주파수 설정값을 조절. A1 실기 전이, 적재 115%까지 강건. **위상 결합 자체가 tripod 사전을 구조적으로 제공**하는 대표 사례.

**Walking on Rough Terrain with Any Number of Legs** — Chen, Wang, Revzen. arXiv 2026. arXiv:2603.09147 — https://arxiv.org/abs/2603.09147
- RL 아님. 세그먼트별 상태기계(WalkNet↔CPG 중간) 6–16족 시뮬. 저자가 "학습 컨트롤러의 발판(scaffold)"으로 제안 — 잔차 정책의 기준 보행기로 쓸 수 있는 후보.

**실무 저장소(동일 급 서보)**
- Z.O.E. Hexapod Isaac Lab (https://github.com/Rithwik-Ravi/Z.O.E.-Hexapod-Isaac-Lab-Reinforced-Learning): ST3215 서보 18-DOF, Isaac Sim 4.5 + RSL-RL PPO. 관측 24-D(선속도·각속도·중력·명령·관절 위치/속도·직전 행동), 행동 = default + 0.25×a, 보상에 **tripod 페널티(접촉 3개에서 벗어나면 −0.2)**, implicit PD kp 15/kd 1.5, 최대 속도 4.5 rad/s. 실기 결과 없음(별 1개, 커밋 2개) — 설정 템플릿 정도로만.
- lukas/hexapod (https://github.com/lukas/hexapod): STS3215 ×18 헥사포드, MuJoCo RL 진행 중. 결과 없음.

**보행 사전(tripod)이 도움이 되는가** — 증거 종합: Lee 2020(FTG 잔차), Kim 2026(감쇠 모방 사전), Kawawa-Beaudan 2022(사전 유무 모두 성공), Bellegarda 2022(CPG 구조), Kim/Park 2025(배리어 스타일 보상), Weddington 2026(LSTM이 스스로 CPG형 리듬 수렴). 결론: **초기 표본 효율·실기 안전·서보 대역폭 보호에는 사전이 유리, 지형 적응 단계에서는 가중치를 줄이거나 떼야 한다.**

---

## 4. 저가 위치제어 서보의 sim-to-real

**Learning Agile and Dynamic Motor Skills for Legged Robots** — Hwangbo, Lee, Dosovitskiy, Bellicoso, Tsounis, Koltun, Hutter. Science Robotics 4(26) 2019. arXiv:1901.08652
- 액추에이터 네트워크(MLP, 입력 = 위치오차·속도 이력 t, t−0.01, t−0.02 → 토크). SEA용이나 "서보를 블랙박스로 배워 시뮬에 끼운다"는 패턴의 원조. Isaac Lab에 ActuatorNetMLP/LSTM 클래스로 구현돼 있음.

**Sim-to-Real: Learning Agile Locomotion for Quadruped Robots** — Tan et al. RSS 2018. arXiv:1804.10332
- Minitaur. **지연과 액추에이터 모델이 reality gap의 주범**, 지연·동역학 무작위화 + 외란이 전이의 핵심. 저가 로봇 sim-to-real의 출발점.

**Reinforcement Learning on Cost-Constrained Quadrupedal Hardware** — Weddington, Ölveczky, Baccus. arXiv 2026. arXiv:2607.26434 — https://arxiv.org/abs/2607.26434  ★이 팀과 가장 닮은 하드웨어 조건
- Mini Pupper 2($300, 브러시 DC 위치 서보, ESP32, **위치 피드백만**). 상호상관으로 **76 ms 수송 지연** 측정, 서보 추종은 ~3 Hz 이상에서 붕괴.
- 시뮬: 500 Hz 물리에 33–43 step 지연 PD. 배치: 25 Hz, LSTM 행동에 8 Hz 버터워스 저역. 유한차분 속도(σ≈3.2 rad/s)는 못 써서 **속도·토크 채널 0으로 둠**. 관절당 ~390 샘플로 학습한 서보 모델이 예측 오차 0.1–1.8 → 0.003–0.03 rad.
- LSTM만 커리큘럼 없이 수렴, MLP는 다단 커리큘럼 필요, GRU/Transformer 미수렴. LSTM이 2.8 Hz CPG형 리듬으로 수렴해 지연에 강함.

**Extended Friction Models for the Physics Simulation of Servo Actuators (BAM)** — Duclusaud, Passault, Padois, Ly. ICRA 2025. arXiv:2410.08650 — https://arxiv.org/abs/2410.08650 , 코드 https://github.com/Rhoban/bam
- 진자 벤치로 Stribeck·하중의존·방향성 마찰 등 M1–M6 모델을 동정, MuJoCo/mjlab로 내보냄. MX-64/106, XL330 등 사전 동정값 제공. 2R 팔에서 Coulomb-점성 대비 오차 50%↓.
- **Open Duck Mini**(https://github.com/apirrone/Open_Duck_Mini, docs/sim2real.md)가 **Feetech STS3215(7.4 V)를 BAM으로 동정**해 MJCF 액추에이터(damping, kp, frictionloss, armature, forcerange)를 채움. 문서 요지: "모터를 정확히 시뮬하지 않으면 정책이 실패하거나 혼돈 동작". 참조 보행은 파라메트릭 워크엔진, BDX 모방 보상 사용. — ROSpider 버스 서보도 같은 절차로 동정 권장.

**Impact of Static Friction on Sim2Real in Robotic RL** — Hu et al. arXiv 2025. arXiv:2503.01255
- 정지 마찰을 뺀 DR은 실기에서 저조; 액추에이터 넷은 평지 전이는 되나 **계단에서 실패**; 정지 마찰 인지 DR(RMA 기반)이 최선. 마찰/토크 비가 큰 저가 관절에 특히 해당.

**Open-source 저가 플랫폼 실기 사례**
- ToddlerBot — Shi, Wang, Song, Liu. arXiv:2502.00893 (2025). 0.56 m 3.4 kg Dynamixel 휴머노이드, "모터 시스템 동정 + 영점 보정"으로 디지털 트윈, RL 보행 zero-shot.
- Berkeley Humanoid Lite — Chi, Liao, … Sreenath. RSS 2025. arXiv:2504.17249. 3D 프린트 사이클로이드 감속 저가 액추에이터, <$5k, RL zero-shot.
- RealAnt — Boney et al. arXiv:2011.03085 (2020). 저가 8-DoF, 실세계 10분 학습.
- Tiny RL for Quadruped Locomotion using Decision Transformers — arXiv:2402.13201 (2024). Petoi Bittle, Isaac Gym; **Bittle은 서보 위치 인코더가 없어 대부분 모방 보상 불가**라고 명시.
- Böhm, Chapman, Pounds — Training Directional Locomotion for Quadrupedal Low-Cost Robotic Systems via DRL. ACRA 2022 / arXiv:2503.11059. Hitec D85MG 서보, **실세계 직접 학습**.
- Hiwonder PuppyPi: 제조사 Gazebo + stable-baselines3 워크플로만 공개(https://www.hackster.io/HiwonderRobot/unleash-your-pi-code-a-robot-dog-puppypi-09a061), 측정된 전이 결과 없음. Stanford Pupper v3: MJX 학습 코드(https://github.com/Nate711/pupperv3-mjx)와 CS123 수업 자료만 — 논문 없음.

**DR 레시피(위 문헌 합집합)**: 행동 지연(상수 또는 범위, Isaac Lab `DelayedPDActuatorCfg(min_delay, max_delay)`), kp/kd ±30–50%, 마찰(동·정지), 관절 댐핑 0.5–3.5×, 링크 질량 0.5–1.7×·CoM 오프셋, 인코더 오프셋 ±0.05 rad, 지면 마찰 0.5–1.25, 주기적 push, 실행 주기 ±5%(Siekmann), 관측 노이즈(legged_gym 값), 토크/속도 한계(서보 스펙·전압 강하 반영).

---

## 5. 정책 구조 선택지 (이 팀 관점)

| 선택 | 근거 문헌 | 비고 |
|---|---|---|
| 관절 위치 타깃 = default + s·a (s 0.25–0.5) | Rudin 2022, Qu 2024, Z.O.E. | 가장 단순·검증됨. 서보 대역폭 넘는 명령 방지에 action_rate 페널티·저역 필터 필요 |
| 보행 생성기 + 잔차(주파수·발 위치 잔차) | Lee 2020, Kim 2026(감쇠 사전), Margolis 2022(위상 클록) | 초기 학습 빠름, 실기 안전. 험지 단계에서 사전 가중치 감쇠 |
| CPG 파라미터 조절 | Bellegarda 2022, Yang 2023, Ouyang 2021 | 행동 차원↓, 리듬 보장. 큰 단에서는 자유도 부족 가능 |
| 이력 길이 | Lee 2 s(100 step@50 Hz), RMA 50 step@100 Hz(0.5 s), Walk-these-ways 수십 step, Weddington LSTM | 지연 76 ms급이면 ≥0.5 s 이력 또는 LSTM |
| 특권 증류 | Lee(TCN), RMA(latent 회귀), Chamorro(비대칭 critic), Qu(2단 증류) | 블라인드에서는 비대칭 critic + RMA형 latent가 구현 간단 |
| 제어 주기 | 50 Hz(Rudin, Miki, Cheng, Hoeller, Kim 2026), 40 Hz(Siekmann), 25 Hz(Weddington, 서보 대역폭 때문), 100 Hz(RMA) | 버스 서보 18개 왕복 통신 시간 먼저 측정 후 결정 |
| 관측 노이즈 | legged_gym 기본값(§1) | 관절 속도는 노이즈 크게 또는 제외 |

---

## 6. 2024–2026 최신: 저가/소형 다리 RL, Isaac Lab

- **Learning-based legged locomotion: state of the art and future perspectives** — Ha, Lee, van de Panne, Xie, Yu, Khadiv. IJRR 2025. arXiv:2406.01152 — 전 분야 리뷰(하드웨어·시뮬·알고리즘·sim-to-real).
- **RL for Quadrupedal Locomotion: Current Advancements and Future Perspectives** — Gurram, Uttam, Ohol. arXiv:2410.10438 (2024) — gait-based vs gait-free 비교, 커리큘럼·보상 정리.
- **Learning Perceptive Legged Robot Locomotion in the Real World: A Systematic Review** — Kurniawan, Zhu, Owaki, Hayashibe. IEEE RAM, 2026-04 (https://ieeexplore.ieee.org/document/11313692) — 외수용 통합 결정사항 체계적 리뷰.
- **Isaac Lab: A GPU-Accelerated Simulation Framework for Multi-Modal Robot Learning** — arXiv:2511.04831 (2025). 액추에이터 클래스(Implicit/IdealPD/DCMotor/**DelayedPD**/RemotizedPD/ActuatorNetMLP/LSTM) 문서: https://isaac-sim.github.io/IsaacLab/main/source/api/lab/isaaclab.actuators.html
- **Isaac Sim-to-Real: RL based Locomotion for Quadrupeds** — Dowdy, Chagas Vaz. IEEE CASE 2025 / arXiv:2607.18135. Go1, Isaac Lab, zero-shot.
- **MuJoCo Playground** — arXiv:2502.08844 (2025). MJX/Warp 기반 sim-to-real 파이프라인; Open Duck/mjlab 계열이 사용. Isaac↔MuJoCo 접촉 모델 차이로 정책 거동이 달라진다는 보고(Liu et al. arXiv:2512.18938) → **sim2sim 검증 단계 권장**.
- **Scaling Rough Terrain Locomotion with Automatic Curriculum RL (LP-ACRL)** — Li, Li, Hutter. arXiv:2601.17428 (2026). 학습 진행도 기반 자동 커리큘럼, ANYmal D 계단·경사·자갈 2.5 m/s.
- **Trajectory-Level Automatic Curriculum Learning for Legged Locomotion on Unstructured Terrain** — Liu et al. arXiv:2608.16164 (2026). 손설계 커리큘럼 대비 최난도 +18.5%.
- **Towards Embodiment Scaling Laws in Robot Locomotion** — Ai et al. CoRL 2025. arXiv:2505.05753. ~1000 형태 학습 → 미지 형태 zero-shot(헥사포드 언급 없음).
- 소형 헥사포드 최신: Qu 2024(IROS), Kim 2026(Actuators), Zhang 2025(RA-L), Biomimetics 2026 — 3절 참조. Isaac Lab + ST3215 헥사포드는 커뮤니티 저장소만 있고 논문은 없음.

---

## 7. 이 팀을 위한 설계 함의

**관측 벡터(학생/배치 정책, 50 Hz 기준)**
- 투영 중력 3 + 몸체 각속도 3 (IMU) [Rudin, Lee]
- 명령 3 (v_x, v_y, ω_z) + 선택: 계단 모드 bool [Chamorro]
- 관절 위치 − 기본자세 18 [Rudin]; 관절 속도 18은 **버스 readback 지연·유한차분 노이즈 측정 후** 포함 여부 결정, 포함 시 노이즈 ≥1.5 rad/s로 무작위화하거나 Weddington처럼 0 처리
- 직전 행동 18 [Rudin, RMA]
- 선택: tripod 위상 클록 2(sin/cos) [Margolis, Siekmann]
- 이력: 위 벡터 0.5–2 s(25–100 step) 스택 → MLP, 또는 LSTM/TCN [Lee, RMA, Weddington]. 몸체 선속도는 추정기 없으니 제외(legged_gym 블라인드 설정과 동일)
- 교사/critic 특권 정보: 발 주변 높이 스캔(각 발 9점 [Lee] 또는 격자 [Rudin]), 발·정강이 접촉, 마찰, 질량 오프셋, 적용된 지연·kp/kd 값 [RMA]

**행동 파라미터화**
- 1단계: tripod 보행 생성기(ROSpider 공식 보행기 또는 Chen/Revzen형 상태기계) 위 **관절 잔차**, 잔차 스케일 0.25 rad, 사전 가중치를 험지 단계에서 감쇠 [Lee 2020, Kim 2026]
- 2단계(목표): default + 0.25–0.5×a 관절 위치 타깃 [Rudin, Qu]; 배치 시 8–10 Hz 저역 필터 [Weddington]
- 정책 주기: 50 Hz로 학습하되, 18서보 버스 왕복이 20 ms를 넘으면 25–30 Hz로 낮추고 시뮬 decimation 일치

**보상 항(가중치는 legged_gym 기본에서 시작)**
- 추종: exp(−|v_xy err|²/0.25)·1.0, yaw rate 0.5 [Rudin]; 계단에서는 위치 진행 보상 + 횡편차 강가중 [Chamorro, Qu]
- 안정: lin_vel_z −2, ang_vel_xy −0.05, 자세(중력 xy) [Rudin]; 몸체·정강이 충돌 −1 [Lee, Rudin]
- 보행 형태: feet_air_time +1 [Rudin]; tripod 접촉수 페널티 또는 배리어 스타일 보상 [Z.O.E., Kim/Park 2025]; 발 클리어런스(스윙 중 발 높이 목표) [Lee, Cheng]; 지형 모서리 5 cm 이내 접촉 페널티 [Cheng]
- 서보 보호: action_rate −0.01, dof_acc −2.5e−7, 토크/전력 −1e−5, 관절 한계 −1, 서보 속도 한계 초과 페널티 [Rudin, Qu]
- 종료: 전복·몸통 접촉 → 종료(only_positive_rewards 권장)

**지형 커리큘럼(L = 다리 길이 ≈ 0.2 m; 난이도 d∈[0,1), Rudin식 10 level)**
0. 평지 + 랜덤 요철 ±0.1 L(±2 cm) — 보행 사전 유지
1. 경사 0–20° + 거친 경사; push 1 m/s [Rudin]
2. 이산 장애물 높이 0.1 L + 0.4 L·d (2 → 10 cm) [Rudin 식 축소]
3. 계단 오르기/내리기 riser 0.2 L → 0.9 L (4 → 18 cm, SpiderPi 실증 범위 [Qu]), tread 30 → 18 cm, riser ±1 cm 노이즈 [Siekmann]; 블라인드 1차 목표는 0.5–0.7 L(10–14 cm)
4. 혼합 지형 + 마찰 0.5–1.25 + 외란; 자동 커리큘럼(LP-ACRL)은 손설계가 막힐 때 도입
- 비율 근거: Rudin 최대 0.23 m/ANYmal 다리 ~0.5 m ≈ 0.45 L(블라인드), Qu 18 cm(비전, SpiderPi), Siekmann 0.2 L(블라인드 2족). 블라인드로 >0.7 L은 문헌상 "기어오르기" 스킬 분리가 필요 [Hoeller, APEX]

**취미용 버스 서보 sim-to-real 위험 Top 3**
1. **지연·대역폭**: 버스 서보 18개의 명령/readback 왕복과 서보 내부 제어 지연(Mini Pupper 2: 76 ms, 추종 ~3 Hz 한계 [Weddington]). 대책: 상호상관으로 지연 실측 → `DelayedPDActuator`로 범위 무작위화 [Isaac Lab, Margolis 20 ms], 정책 주기 하향 + 행동 저역 필터, LSTM 또는 ≥0.5 s 이력.
2. **액추에이터 토크·마찰·백래시 모델 오차**: 정지 마찰 누락 DR은 계단에서 실패 [Hu 2025]; 모터를 정확히 넣지 않으면 정책이 혼돈 동작 [Open Duck]. 대책: BAM 진자 벤치로 STS/Hiwonder 서보 동정(STS3215 사전값 있음) [Duclusaud 2025], kp/kd·frictionloss·forcerange 무작위화, 전압 강하 반영한 forcerange 하한, 액추에이터 네트워크는 보조로만.
3. **피드백 결핍(속도·접촉 없음, 노이즈 IMU)**: 유한차분 속도 노이즈 [Weddington], 접촉 추정은 이력으로만 [Lee, RMA]. 대책: 관측에서 속도 제거/강노이즈, 특권 critic + 이력 기반 암묵 추정, 시뮬에서 IMU 바이어스·노이즈·인코더 오프셋 ±0.05 rad [Siekmann], 질량·CoM(RPi·배터리·팔 유무) 무작위화. 추가: Isaac↔MuJoCo 접촉 차이 [Liu 2025] → 배치 전 sim2sim 검증.

**확인하지 못한 것**: Azayev 코드 저장소(없거나 비공개), RA-L 2025 Zhang·Biomimetics 2026 초록(접근 차단), RMA의 100 Hz/50-step(기억 기준), Lee 2020의 정책 주기(보충자료 400 Hz 표기 vs 이력 0.02 s 간격 — 상충, 50 Hz 샘플링으로 해석), "Learning to climb high steps" 제목 논문(미발견).
