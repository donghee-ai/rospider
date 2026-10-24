---
id: ref-rl-reward-design
title: 리서치 — 다리 로봇 RL 보상 설계 (legged_gym·Isaac Lab·Spot·WTW·계단·6족, 가중치 표와 ROSpider 권장표)
type: reference
status: active
updated: 2026-10-24
tags: [research, rl, reward, locomotion, hexapod]
related: [index-facts, ref-rl-locomotion-papers, ref-rl-locomotion-repos, exp-0028, adr-0014]
---

> 보상 설계 조사 에이전트(2026-10-24, 저장소 소스·논문 PDF 직접 대조)를 그대로 옮긴 것. 숫자는 출처 링크로 확인할 것.

## 보고: 6족(ROSpider) 보행 RL 보상 설계 참고 문헌 조사

조사 범위: legged_gym·Isaac Lab(main, 2026-10 기준)·unitree_rl_lab·walk-these-ways 실제 소스(GitHub raw) + 논문 PDF 11편(pdftotext로 표 추출). 팀 설정은 `rl/rospider_rl/env_cfg.py`, `mdp.py`, `terrain.py`를 직접 읽어 대조했다. 아래 숫자는 모두 원문에서 읽은 값이고, 확인 못 한 것은 그렇게 표시했다.

---

### 0. 팀 설정에서 발견한 핵심 사실 (문헌 대조 전에)

| 항목 | 팀 값 (`rl/rospider_rl/env_cfg.py`) | 함의 |
|---|---|---|
| `track_lin_vel_xy_exp` std² = 0.05, 명령 0.2 m/s | **가만히 서 있어도** exp(−0.04/0.05)=0.45 → 1.5×0.45 = **0.67/s** 획득 | Go2(명령 1 m/s, std²=0.25)는 정지 시 exp(−4)=0.018. 즉 팀 커널은 Go2보다 25배 느슨함 |
| `alive` +1.0 | 정지 시 +1.0/s 추가. 정지 수익 ≈ 0.67+1.0+각속도 0.75 = **2.4/s**, 완벽 보행 ≈ 3.25/s − 벌점 − 낙상 위험 | "서서 버티기"가 거의 최적해 |
| 몸통 접촉 = 벌점 −0.5 (종료 아님), 종료는 `bad_orientation` 70°만 | legged_gym·Isaac Lab·Spot·unitree_rl_lab 전부 몸통 접촉은 **종료** | 배 깔고 버티는 상태가 허용됨 |
| `tripod_contacts` = \|접지 발 수 − 3\| | 삼각보행 전환 순간(6발 접지)마다 벌점 → 정상 전환도 벌함. 위상 기반(WTW/Siekmann) 방식이 표준 | §3 참고 |
| 지형 타일 8 m, 계단 `platform_width` 2.0 m, 승급 1.5 m | 0.2 m/s×20 s = 최대 4 m. 플랫폼 중심에서 **1 m 걸어야 첫 계단**, 승급(1.5 m)은 계단 0.5 m만 올라도 달성 → 계단 경험 자체가 적음 | Chamorro는 계단 아래 0.3–1 m에 스폰 |

---

### 1. 표준 가중치 표 (원문 그대로)

#### 1-1. legged_gym (Rudin 2022) `legged_robot_config.py` 기본(=rough) — [소스](https://github.com/leggedrobotics/legged_gym/blob/master/legged_gym/envs/base/legged_robot_config.py)

| 항목 | 가중치 | 비고 |
|---|---|---|
| tracking_lin_vel | 1.0 | exp(−err²/0.25) |
| tracking_ang_vel | 0.5 | |
| lin_vel_z | −2.0 | |
| ang_vel_xy | −0.05 | |
| orientation | 0 (flat: −5.0) | rough는 끔 |
| torques | −1e-5 (A1/Go2: −2e-4) | |
| dof_acc | −2.5e-7 | |
| action_rate | −0.01 | |
| feet_air_time | 1.0 (flat: 2.0) | Σ(t_air − 0.5)·첫접촉, \|cmd\|<0.1이면 0 |
| collision | −1.0 | |
| base_height | 0 | rough는 끔 |
| dof_pos_limits | 0 (A1/Go2: −10) | |
| feet_stumble | 0 | 수평력 > 5×수직력인 발 존재 |
| stand_still | 0 | \|cmd\|<0.1일 때 Σ\|q−q_def\| |
| **termination** | **0** | reset & ~timeout |
| **only_positive_rewards** | **True** | 총합을 0으로 클립 **후** termination 더함 |

- 모든 스케일 × dt (`_prepare_reward_function`). 몸통 접촉 = 종료. 코드 주석: *"negative total rewards are clipped at zero (avoids early termination problems)"*.
- 지형 교육과정: 이동거리 > 타일길이/2 승급, < 명령거리/2 강등.
- 논문 표(arXiv 2109.11978 Table 2)는 코드와 조금 다름(lin_vel_z 4dt, action rate 0.25dt, feet air time 2dt). **코드가 기준.** 논문은 time-out 시 critic bootstrapping으로 보상 10–20 % 개선 보고.

#### 1-2. Isaac Lab (main, `core/velocity/velocity_env_cfg.py`) — [소스](https://github.com/isaac-sim/IsaacLab/blob/main/source/isaaclab_tasks/isaaclab_tasks/core/velocity/velocity_env_cfg.py)

기본: track_lin 1.0(std √0.25), track_ang 0.5, lin_vel_z −2, ang_vel_xy −0.05, torques −1e-5, dof_acc −2.5e-7, action_rate −0.01, feet_air_time 0.125 (threshold 0.5), undesired_contacts(THIGH) −1, flat_orientation 0, dof_pos_limits 0. 종료: time_out, base_contact. action scale 0.5, 20 s, 50 Hz. **alive/termination 항 없음.** RewardManager가 weight×step_dt.

- **Go2 rough** (`config/go2/rough_env_cfg.py`): scale 0.25, feet_air_time **0.01**, torques −2e-4, track 1.5/0.75, action_rate −0.005, **base_height_l2 −30 (target 0.4, height_scanner 보정)**, undesired_contacts 제거, 계단 높이 (0.025, 0.12). Go2 flat: flat_orientation −2.5, feet_air_time 0.25.
- **ANYmal-C rough**: 기본값 그대로(오버라이드 없음).
- **Spot flat** (`contrib/velocity/config/spot/flat_env_cfg.py`, 50 Hz, scale 0.2) — [rewards.py](https://github.com/isaac-sim/IsaacLab/blob/main/source/isaaclab_tasks/isaaclab_tasks/contrib/velocity/config/spot/mdp/rewards.py):

| 항목 | 가중치 | 식 |
|---|---|---|
| gait (GaitReward) | **+10** | 동기쌍(FL-HR, FR-HL) air/contact 시간 차² 와 비동기쌍 air↔contact 차²(각 max_err 0.2로 clip)의 exp(−·/0.1) 곱; cmd=0이면 0 |
| air_time | +5 | mode_time 0.3; 발마다 min(max(t_air,t_contact), 0.3) |
| base_linear_velocity | +5 | exp(−‖e‖/1.0)·ramp |
| base_angular_velocity | +5 | exp(−\|e\|/2.0) |
| foot_clearance | +0.5 | exp(−Σ(z_f − 0.1)²·tanh(2‖v_xy,f‖) / 0.05) |
| air_time_variance | −1 | var(clip(t_air,0.5)) + var(clip(t_contact,0.5)) |
| base_motion | −2 | 0.8·v_z² + 0.2·Σ\|ω_xy\| |
| base_orientation | −3 | |
| foot_slip | −0.5 | Σ 접지·‖v_xy,f‖ |
| joint_pos | −0.7 | ‖q−q_def‖, 정지 시 ×5 |
| action_smoothness −1, joint_vel −1e-2, joint_acc −1e-4, joint_torques −5e-4 | | |

종료: body/leg 접촉, out_of_bounds. alive 없음.

- **H1(인간형)**: `termination_penalty = is_terminated × −200`, feet_air_time_positive_biped 0.25 ([Isaac Lab rewards 소스](https://isaac-sim.github.io/IsaacLab/v2.3.0/_modules/isaaclab/envs/mdp/rewards.html), [정리 페이지](https://modulabs.notion.site/H1-Reward-Function-2475c8e5427d80229648c936a058e1c2)). `is_terminated_term`으로 time_out 제외 가능.

#### 1-3. unitree_rl_lab Go2 (`robots/go2/velocity_env_cfg.py`) — [소스](https://github.com/unitreerobotics/unitree_rl_lab/blob/main/source/unitree_rl_lab/unitree_rl_lab/tasks/locomotion/robots/go2/velocity_env_cfg.py)

track 1.5/0.75(std √0.25), lin_vel_z −2, ang_vel_xy −0.05, joint_vel −0.001, joint_acc −2.5e-7, torques −2e-4, **action_rate −0.1**, **dof_pos_limits −10**, energy −2e-5, flat_orientation −2.5, joint_pos −0.7(stand_still_scale 5, vel_thr 0.3), feet_air_time 0.1(thr 0.5), **air_time_variance −1**, **feet_slide −0.1**, undesired_contacts(hip/thigh/calf/Head) −1. 종료: time_out, base_contact, bad_orientation 0.8 rad. scale 0.25. **alive/termination/base_height 없음.**

#### 1-4. walk-these-ways (Margolis & Agrawal 2022) — [train.py](https://github.com/Improbable-AI/walk-these-ways/blob/master/scripts/train.py), [corl_rewards.py](https://github.com/Improbable-AI/walk-these-ways/blob/master/go1_gym/envs/rewards/corl_rewards.py), [논문](https://arxiv.org/abs/2212.03238)

| 항목 | 코드 스케일 | 식 |
|---|---|---|
| tracking_lin/ang (논문표 0.02 / 0.01 = 1·dt / 0.5·dt) | | exp(−err²/σ) |
| tracking_contacts_shaped_force | **4.0** | −Σ_foot (1−C_des)·(1−exp(−F²/100)) /4 (스윙 발에 힘 벌점) |
| tracking_contacts_shaped_vel | **4.0** | −Σ_foot C_des·(1−exp(−v²/10)) /4 (지지 발 속도 벌점) |
| feet_clearance_cmd_linear | −30 | Σ (h_target − h_foot)²·(1−C_des), h_target = h_cmd·삼각위상 + 0.02 (h_cmd ∈ [0.03, 0.35]) |
| raibert_heuristic | −10 | 몸틀 발 위치와 Raibert 목표(위상·v_cmd·0.5/f) 차² |
| orientation_control −5, jump 10, feet_slip −0.04, action_smoothness_1/2 −0.1, dof_vel −1e-4, lin_vel_z −0.02, ang_vel_xy −0.001, collision −5, feet_air_time 0 | | |
| C_des: 위상에 Normal(0, κ=0.07).cdf 두 개로 만든 부드러운 접지 지표 | | |

- **음수 처리**: `only_positive_rewards_ji22_style = True`, `sigma_rew_neg = 0.02` → **총보상 = Σ양수 × exp(Σ음수 / 0.02)**. 논문 문장: *"the robot might abandon its task or choose an early termination when the task reward is overwhelmed by penalties … we force the total reward to be a positive linear function of the task reward."* 종료: 몸 높이 < 0.05 m, roll/pitch > 1.6 rad. alive 없음.

#### 1-5. Margolis "Rapid Locomotion" 2022 (Table VI) — [arXiv 2205.02824](https://arxiv.org/abs/2205.02824)
xy vel 0.02, yaw 0.01, v_z −0.04, ω_xy −0.001, base height −0.6, orientation −0.002, self-collision −0.02, joint limit −0.2, torques −2e-7, joint acc −5e-9, action rate −2e-4, foot airtime +0.02 (Σ t_air·1_new_contact). (표의 값은 이미 ×dt.) alive 없음, PPO reward normalization 사용.

#### 1-6. DreamWaQ (Nahrendra 2023, Table I) — [arXiv 2301.10602](https://arxiv.org/abs/2301.10602)
lin 1.0·exp(−4‖e‖²), ang 0.5·exp(−4e²), v_z −2, ω_xy −0.05, orientation \|g_xy\|² −0.2, joint acc −2.5e-7, joint power \|τ\|\|θ̇\| −2e-5, **body height (h_des−h)² −1.0**, **foot clearance (p_des−p_f,z)²·v_f,xy −0.01**, action rate −0.01, smoothness −0.01, power distribution var −1e-5. alive/termination 없음(legged_gym 기반 → 클립). 교육과정 10단계, 계단 포함; 계단 성공률 수치 표는 없음(정성 결과).

#### 1-7. Hwangbo 2019 (Science Robotics, 보충자료 S3) — [arXiv 1901.08652](https://arxiv.org/abs/1901.08652)
비용 = 각속도 추종 6Δt·K(·), 선속도 10Δt·K(4·e), 토크 0.005Δt, 관절속도 0.03Δt, **발 들기 0.1Δt·(0.07 m − p_z)²·‖v_ft‖ (스윙 발)**, 발 미끄럼 2.0Δt·‖v_ft‖(접지 발), 자세 0.4Δt, 부드러움 0.5Δt·‖τ_t−τ_{t−1}‖². **종료(관절한계 위반·몸통 접지) 시 비용 1** — *"The value of the termination cost is not tuned: since only the ratio between the cost coefficients is important."* **교육과정 계수 k_c**: 목표항 제외 전 비용에 곱, k_{c,j+1} = k_{c,j}^{k_d}, k_0 = 0.3, k_d = 0.997. *"k_0 should be chosen to prevent the initial tendency to stand still."* 로지스틱 커널은 비용 하한 0 → *"termination becomes less favorable."*

---

### 2. 계단/단차 전용 항

| 출처 | 항 | 식 / 값 |
|---|---|---|
| **Chamorro 2024** (ICRA, 2402.06143) | 위치 기반 과제. r_position **10**: 6 s 에피소드 중 **마지막 2 s만** (1/T_r)·1/(1+‖x−goal‖²); r_pos_bias 1.0: ẋ·(goal−x)/(‖ẋ‖‖goal−x‖), r_position이 최대의 절반 도달 시 제거; **r_stall 1.0: ‖ẋ‖<0.1 m/s이고 목표 0.5 m 밖이면 −1**; r_face_goal 0.1 | 계단 아래 0.3–1 m에서 스폰, 목표는 계단 위. 12단 교육과정: 앞 6단은 단일 스텝 높이 증가, 뒤 6단은 5단 연속. 승급 = 목표 20 cm 이내, 강등 = 50 cm 밖 |
| **Rudin 2022** "Advanced skills" (2209.12827) | 같은 계열. r_bias는 r_task가 최대의 50 % 되면 제거. **stall −1 (‖ẋ‖<0.1 & 목표 0.5 m 밖)** 도입 이유: 할인율 때문에 "끝까지 기다렸다 막판 질주"하는 해 방지. 발 가속 벌점 c₅Σ‖ẍ_f‖² 추가 | 속도 추종 대비 계단·경사 최대 난도 상승 보고 |
| **Qu 2024 SpiderPi 6족** (2412.10628, Table I 계단 열) | 전진 clip(v_x, ±0.4) **+1e2**; v_y² −1e1; **전역 y 이탈 ‖y−y₀‖² −1e2**; action rate −5e-1; joint acc −1e-5; joint limit −1; 나머지(heading, yaw, 충돌, 토크, 자세) **0** | 보행 사전지식 없음, 18관절 직접 출력, 명령 없는 전진 과제. 교육과정: 라이저 4.5→18 cm, 트레드 30→18 cm |
| **Cheng 2023 Extreme Parkour** (2309.14341) | r_tracking = min(⟨v, d̂_w⟩, v_cmd) (월드 프레임, waypoint 방향); **r_clearance = −Σ_i c_i·M[p_i]** (접지 발이 모서리 5 cm 이내면 1); 가중치는 논문 본문에 없음(저장소 설정 확인 필요 — 기억상 feet_edge −1, feet_stumble −1, 미확인) | NoClear 제거군은 모서리 밟기 ↑, 실기 낙상 ↑ |
| **Zhuang 2023 Robot Parkour** (2309.05665) | r_forward = −α₁\|v_x − v_t\| − α₂\|v_y\|² + α₃e^{−\|ω_yaw\|}, r_energy = −α₄Σ\|τq̇\|², **r_alive = 2**; climb: α₁=1, α₂=1, α₃=0.1, α₄=2e-6; 침투 벌점 α₅=α₆=1e-2 (×v_x) | alive가 있는 이유: 전진항이 음수(−L1)라 양수 기준선 필요. 소프트 역학 교육과정 |
| **legged_gym** | feet_stumble: 수평력 > 5×수직력 (기본 0) | |
| **Siekmann 2021 계단** (2105.08328) | **계단 전용 보상 없음** — 계단 지형 무작위화(라이저 10–21 cm, 런 24–30 cm, ±1 cm 노이즈)만 추가. 주기 보상 R = 1 − E[ρ], 좌/우 힘·속도 각 0.140, 자세 0.140, 전진 0.140, 측면 0.078, action diff 0.028, 토크 0.028 | |
| **Solo12** (2309.16683) | 발 들기 20·Σ(p_z − 0.06)²·‖ṗ_xy‖^0.5, 미끄럼 0.07, 자세 3.0, v_z 1.2, 속도 6.0·exp(−‖e‖²) | |
| **발 높이 계산 방식** | Hwangbo/DreamWaQ/Solo12/Spot: 발 z(평지 기준) × 발 수평속도(스윙 가중). 울퉁불퉁 지형은 발 아래 지형 높이(레이캐스트)를 빼야 함. WTW: 위상 삼각파 × 명령 높이 + 0.02 | |

---

### 3. 6족 전용

| 출처 | 내용 |
|---|---|
| **Two-step reward 6족** (2401.12389, Table I/V) | 1단계 보행 보상: 스윙 힘 추종 **4dt**, 지지 속도 추종 **4dt** (WTW 식, C_des는 위상), Raibert **10dt**, 스윙 높이 Σ(h_f − h_des)²·C_des **2dt**; 기본: lin 1dt·exp(−‖e‖²/0.15), ang 0.8dt, v_z 2dt, ω_xy 0.05dt, 몸높이 0.2dt, 토크 1e-5dt, 가속 2.5e-7dt, action rate 0.01dt, 충돌 0.1dt, 토크/속도 한계 0.01/0.1dt, 접촉력 0.02dt. 20 s, 50 Hz. **핵심 결과(Table V)**: 기본보상(BR) 10/15/20 cm 계단 60/40/40 %, **BR+직접 보행보상 20/0/0 %**, BR+경험(AMP) 보상 100/100/100 %. 원문: *"direct gait rewards overly constrained the gait"*, 그리고 6족 18관절은 *"often leading the robot to neglect two legs."* |
| **Liu 2025 6족 AMP** (2511.03167, Table I) | lin 1·exp(−‖e‖²/0.15), ang 0.5, **스타일 r_s = max(0, 1 − 0.25(D−1)²) ×1**, v_z −1, ω_xy −0.08, 토크 −2e-6, 가속 −1.5e-7, action rate −0.01, 충돌 −0.05, 토크/속도 한계 −0.05/−0.5, 접촉력 −0.1. 스타일 보상 없으면 계단 난도 못 올림. 25.5 kg, 30 cm. |
| **Yang 2023 CPG+RL 6족** (2310.07744) | lin 4·φ, ang 1·φ (φ=exp(−‖·‖²/0.25)), v_z −1, ω_xy −0.05, hip 회전 −0.5, 관절속 −0.001, 가속 −2.5e-7, action rate −0.01, 토크 −1e-4, 충돌 −1, feet_air_time Σ(t−0.5) **1**. 보상 2(추종+토크+충돌만)로도 거의 같은 곡선. 삼각보행은 CPG 결합 위상으로 고정(보상 아님). |
| **Siekmann 2021 / WTW 위상식** | 접지 지표 C(φ)를 von Mises/Normal cdf로 부드럽게; 스윙 중 힘·지지 중 속도만 벌점 |
| "Z.O.E. 삼각 벌점", "Kim 2026 감쇠 모방 사전" | **문헌에서 찾지 못함.** Z.O.E.는 팀 `mdp.py` 주석의 자체 명칭으로 보임. 감쇠 모방은 DecAP(4족, 토크) 정도가 유사. |
| 몸 높이·피치 | 6족 논문 모두 몸높이 L2 (0.2dt~−1.0) 수준, 자세 벌점은 Qu(계단)에서 0. |

---

### 4. alive 보너스 vs 전진 — 문헌의 결론

1. **Reda·Tao·van de Panne 2020** ([2010.04304](https://arxiv.org/abs/2010.04304), §9): survival bonus {0, 1, 5} 비교(Walker2D). *"If the survival bonus term is too large … the algorithm exploits the survival bonus reward while neglecting other reward terms. This results in a character that balances but never steps forward."* 요약: *"Values that are too small or too large leads to local minima corresponding to falling-forward and standing still, respectively."*
2. **Solo12** ([2309.16683](https://arxiv.org/abs/2309.16683)): *"the agent may learn to neglect the positive reinforcement signal from following the command velocity and learn to stand still, since this optimizes several penalty terms."* 해결 = **보상 교육과정** r = r_vel − k_c·r_pen, k_c 0→1 선형 증가(Hwangbo 식).
3. **Hwangbo 2019**: 종료 비용 1 고정, 나머지 비율만 조정; k_0=0.3로 "초기 정지 경향" 방지.
4. **legged_gym/Isaac Lab/Spot/unitree_rl_lab/DreamWaQ/Margolis**: **alive 항 전부 없음.** 추종 보상이 양수 지수 커널이라 살아 있을 때만 받을 수 있어 생존 유인이 내재. legged_gym은 음수 총합 0 클립 + 종료 항 분리; WTW는 양수×exp(음수/0.02) 곱.
5. alive가 있는 경우: Zhuang(+2, 전진항이 음수 L1이라 필요), Isaac Lab H1(alive 대신 **termination −200**), Chamorro/Rudin 2022(**stall −1**로 정지를 직접 벌함).
6. dt 스케일: legged_gym·Isaac Lab은 weight×dt 자동, Hwangbo·WTW·Margolis 표는 Δt를 명시(0.02 = 1×dt). 팀의 alive 1.0 = +0.02/스텝 = 추종 최대(1.5)의 67 %.
7. 보상 교육과정: Hwangbo(지수적 k_c), Solo12(선형 k_c), Rudin 2022/Chamorro(bias 항 자동 제거), 2026 논문(자세·접촉력 벌점만 단계적 증가). Isaac Lab에는 `mdp.modify_reward_weight(term_name, weight, num_steps)` 교육과정 항이 있어 바로 쓸 수 있다.

---

### 5. 계단 평가 프로토콜

| 출처 | 방식 |
|---|---|
| Chamorro 2024 | 시뮬 단일 스텝 **14/18/22/26/30 cm**, 로봇당 **2000회**, 스폰 계단 아래 0.3–1 m, 성공 = 6 s 안에 목표 ±20 cm |
| Qu 2024 (SpiderPi) | 실제 계단 3곳(7, 7, 8단), 계단 앞 **20 cm** 기본 자세에서 시작, **10회 평균 '완료 단 수'** (예 6.0/7, 7.6/8). 넘어지거나 걸리면 중단 |
| Siekmann 2021 | 시뮬 **150회**, 5단(라이저 17 cm, 런 30 cm), 성공 = 꼭대기 도달·무낙상; 실기 10회씩(상행 80 %, 하행 100 %) |
| Liu 2025 6족 | 계단 **3–20 cm**, 0.3 m/s로 10 s, **10회**, 성공 = 낙상 없이 통과 |
| Two-step 6족 | **10/15/20 cm**, 5세트, 성공률 % |
| Zhuang 2023 | 100회×3시드, 최대 3.6 m, 높이 0.2–0.5 m별 성공률(0.40 m 80 %) |
| Cheng 2023 | 256대, 난도 순 코스, 지표 = 정규화 X 이동(MXD) + 모서리 밟기 빈도(MEV); 실기 5회 |
| Rudin 2022 | **95 % 성공률**을 내는 최대 지형 난도를 보고 |
| Yang 2023 | 20 s 동안 몸통이 땅에 안 닿으면 성공 |

팀 권장: 단일 스텝 높이 {2, 4, 6, 8, 10} cm 타일, 스폰은 스텝 **0.3–0.5 m 앞**, 성공 = 10 s 안에 몸통 중심이 윗단 모서리를 0.3 m 지나고 종료 없음, 높이별 ≥ 200 env; 5단 연속은 Qu처럼 '완료 단 수'도 기록.

---

### 6. ROSpider 권장 보상표 (Isaac Lab 가중치 관례, 내부 ×dt)

| 항 | 식 | 권장 | 현재 | 근거 |
|---|---|---|---|---|
| track_lin_vel_xy_exp | exp(−‖v_cmd − v_xy‖²/std²) | 1.5, **std = 0.10 (std² 0.01)** | 1.5, std² 0.05 | Go2 기준 cmd²/std² = 4 유지. 정지 보상 0.45→0.018 |
| track_ang_vel_z_exp | | 0.75, std² 0.1 유지 | 같음 | cmd 0.8 rad/s → 비율 6.4, 적절 |
| **progress (신규)** | clip(v_xy·ĉ_cmd, −v_cmd, v_cmd)/max(v_cmd, 0.05); cmd<0.03이면 0 | **+0.5** | 없음 | Cheng Eq.2, Qu +1e2(상대 최대), Zhuang. 선형 커널은 정지에서 기울기 유지 |
| **alive** | | **0 (제거)** | +1.0 | Reda 2020, legged_gym/Isaac Lab/Spot 전부 없음 |
| **termination (신규)** | is_terminated_term(bad_orientation, base_contact) | **−100** (유효 −2 = 과제 최대 ~1 s) | 없음 | H1 −200, Hwangbo 종료비용 1 vs Δt 비용 |
| base_contact | 종료로 전환 (벌점 −0.5 삭제) | 종료 | 벌점 −0.5 | legged_gym·Isaac Lab·Spot·unitree 공통 |
| feet_air_time | Σ(t_air − thr)·첫접촉 | 0.25, thr 0.2, **발 몸체만** | 0.5, body_names '.*' | Go2 rough 0.01~flat 0.25; '.*'이면 모든 몸체 접촉 포함(확인 필요) |
| **air_time_variance (신규)** | var(clip(t_air,0.5)) + var(clip(t_contact,0.5)) 6발 | −0.5 | 없음 | Spot/unitree −1.0; 삼각 대칭 보존 |
| **gait_phase (교체)** | (1/6)Σ[(1−C_i)·exp(−F_i²/σ_f) + C_i·exp(−‖v_xy,i‖²/σ_v)], C_i = 사전 보행기 위상에서 Normal cdf(κ≈0.07); σ_f ≈ 5 N² (3 kg, 발당 ~5 N), σ_v ≈ 0.05 | **+0.3**, 1000 iter 후 0.1로 감쇠 | tripod_contacts −0.05 (\|n−3\|) | WTW 4·4, two-step 4dt·4dt(양수형으로 바꿔 클립 문제 회피). two-step Table V: 강한 직접 보행보상은 계단 0 % |
| **foot_clearance (신규)** | exp(−Σ(h_i − h_t)²·tanh(2‖v_xy,i‖)/σ), h_i = 발 z − 발 아래 지형 z(레이캐스트) | +0.5, h_t = 0.05 m(계단 단계면 STEP_MAX+0.02), σ = 0.01 | 없음 | Spot +0.5(0.1 m), Hwangbo 0.07 m(키 ~0.5), Solo12 6 cm(키 0.24), DreamWaQ −0.01 |
| **feet_stumble (신규)** | any(\|F_xy\| > 5\|F_z\|) | −0.5 | 없음 | legged_gym 식; 계단 모서리 걸림 억제 |
| flat_orientation_l2 | | **−0.2** | −1.0 | legged_gym rough 0, Isaac Lab rough 0, Qu 계단 0 |
| base_height_l2 (scanner) | | −5~−10 유지 | −10 | Isaac Lab Go2 −30, DreamWaQ −1; 6족은 몸을 띄워야 하므로 과하지 않게 |
| lin_vel_z_l2 / ang_vel_xy_l2 | | −2 / −0.05 유지 | 같음 | 공통 |
| dof_torques_l2 | | −2e-4 유지 | 같음 | Go2 |
| dof_acc_l2 | | −1e-9 유지(사실상 0) | 같음 | 서보라 의미 적음 |
| action_rate_l2 | | −0.01 유지 | 같음 | 공통 |
| dof_pos_limits | | −1 → −5 | −1 | A1/Go2 −10 |
| undesired_contacts(femur/coxa) | | −0.5 유지, **tibia는 제외** | −0.5 | 계단 모서리에 정강이 닿는 건 정상 |
| joint_vel_over_servo | | −0.005 유지 | 같음 | 하드웨어 제약 |
| 보상 교육과정 | `modify_reward_weight`로 벌점 전체를 k_c 0.3→1.0 (첫 500–1000 iter) | 적용 | 없음 | Hwangbo k_0 0.3, Solo12 0→1 |
| 지형(보상 아님) | 계단 `platform_width` 2.0 → **0.6–0.8 m**, 타일 8 m → 4 m, 승급 = max(1.0 m, 0.5·v_cmd·T), 강등 0.25 유지 | | 플랫폼 2.0, 승급 1.5 m | Chamorro 스폰 0.3–1 m; 현재는 에피소드 대부분을 평평한 플랫폼에서 소비 |

양수:음수 비율 점검: Hwangbo "비율만 중요", WTW "벌점이 과제보상을 압도하면 포기/조기종료". 로그에서 에피소드 벌점 합이 과제보상 합의 50 %를 넘으면 k_c를 낮춰 시작.

---

### 7. 먼저 바꿀 3가지

1. **alive 1.0 제거 + 추종 std를 0.1로 조이기 + bad_orientation/base_contact 종료 벌점 −100.** 현재는 정지가 2.4/s, 완벽 보행이 3.25/s로 차이가 작고 낙상 위험이 그 차이를 지운다. std 0.1이면 정지 추종 보상이 0.67→0.03/s로 떨어져 "서서 버티기"가 더는 최적이 아니다 (Reda 2020, legged_gym 설계, Hwangbo).
2. **계단 지형 기하 수정**: 플랫폼 2.0 m → 0.6–0.8 m, 타일 4 m, 승급 기준을 명령거리 비율로. 지금은 0.2 m/s 로봇이 첫 계단까지 1 m를 걸어야 하고 1.5 m에서 승급되므로 계단 데이터가 거의 없다 — "계단을 거의 안 오른다"의 직접 원인 후보 (Chamorro 스폰 규칙, legged_gym 교육과정 논리).
3. **삼각 벌점 \|n−3\| → 위상 기반 접지 스케줄 보상(+0.3, 감쇠) + 발 들기 보상(+0.5, 지형 기준 0.05 m) + stumble −0.5.** 전환 순간을 벌하지 않고, two-step 6족 논문(Table V)이 보여준 "강한 직접 보행보상 → 계단 0 %"를 피하려 약하게·감쇠로 둔다. 발 들기는 Hwangbo/Spot/DreamWaQ/Solo12 전부에 있고 팀 표에는 없다.

### 미확인·주의
- Cheng 2023 모서리/stumble 가중치는 논문 본문에 없음(저장소 설정 확인 필요).
- Qu 2024 Table I은 지수 표기(12 = 1e2, −11 = −1e1, −5−1 = −5e-1, −1−5 = −1e-5)로 읽음 — PDF 원본 대조 권장.
- Isaac Lab Go2 rough의 base_height −30/target 0.4는 **오늘 main** 기준; 2.x 릴리스와 다를 수 있음.
- "Z.O.E.", "Kim 2026"은 외부 문헌에서 발견되지 않음.
- 팀 `feet_air_time`·`tripod_contacts`의 `body_names='.*'`가 발만 가리키는지(contact_forces 센서 범위) 확인 필요.

### 참고 파일
- 팀 설정: `/home/danny/projects/project_2026/rospider/rl/rospider_rl/env_cfg.py`, `mdp.py`(`terrain_levels_small`, `tripod_contacts`), `terrain.py`
- 추출 텍스트: `/tmp/claude-1002/-home-danny-projects-project-2026-rospider/603a9c7c-4664-48ce-9a70-87e9df64e32a/scratchpad/pdf/*.txt` (cheng, zhuang, dreamwaq, hwangbo, twostep, liu2511, margolis, siekmann, siekstairs, rudin, rudin2022, wtw, qu, solo12, reda)

Sources: [legged_gym config](https://github.com/leggedrobotics/legged_gym/blob/master/legged_gym/envs/base/legged_robot_config.py) · [legged_gym env](https://github.com/leggedrobotics/legged_gym/blob/master/legged_gym/envs/base/legged_robot.py) · [Rudin 2022](https://arxiv.org/abs/2109.11978) · [Isaac Lab velocity_env_cfg](https://github.com/isaac-sim/IsaacLab/blob/main/source/isaaclab_tasks/isaaclab_tasks/core/velocity/velocity_env_cfg.py) · [Isaac Lab Spot](https://github.com/isaac-sim/IsaacLab/blob/main/source/isaaclab_tasks/isaaclab_tasks/contrib/velocity/config/spot/flat_env_cfg.py) · [Isaac Lab Go2 rough](https://github.com/isaac-sim/IsaacLab/blob/main/source/isaaclab_tasks/isaaclab_tasks/core/velocity/config/go2/rough_env_cfg.py) · [unitree_rl_lab Go2](https://github.com/unitreerobotics/unitree_rl_lab/blob/main/source/unitree_rl_lab/unitree_rl_lab/tasks/locomotion/robots/go2/velocity_env_cfg.py) · [walk-these-ways train.py](https://github.com/Improbable-AI/walk-these-ways/blob/master/scripts/train.py) · [WTW paper](https://arxiv.org/abs/2212.03238) · [Margolis rapid](https://arxiv.org/abs/2205.02824) · [DreamWaQ](https://arxiv.org/abs/2301.10602) · [Hwangbo 2019](https://arxiv.org/abs/1901.08652) · [Chamorro 2024](https://arxiv.org/html/2402.06143v1) · [Rudin 2022 advanced skills](https://arxiv.org/abs/2209.12827) · [Qu 2024 SpiderPi](https://arxiv.org/abs/2412.10628) · [Cheng 2023](https://arxiv.org/abs/2309.14341) · [Zhuang 2023](https://arxiv.org/abs/2309.05665) · [Siekmann 2021 periodic](https://arxiv.org/abs/2011.01387) · [Siekmann 2021 stairs](https://arxiv.org/abs/2105.08328) · [Two-step 6족](https://arxiv.org/abs/2401.12389) · [Liu 2025 6족 AMP](https://arxiv.org/abs/2511.03167) · [Yang 2023 CPG](https://arxiv.org/html/2310.07744v1) · [Solo12](https://arxiv.org/abs/2309.16683) · [Reda 2020](https://arxiv.org/abs/2010.04304) · [Isaac Lab H1 정리](https://modulabs.notion.site/H1-Reward-Function-2475c8e5427d80229648c936a058e1c2)
