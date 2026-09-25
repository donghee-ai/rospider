---
id: ref-sim2real-constants
title: sim-to-real 실무 관행과 상수 — 조사 보고서
type: reference
status: active
updated: 2026-09-25
tags: [research, sim-to-real, system-identification, domain-randomization, servo, friction, sensor-noise]
related: [index-facts, ref-sim-fidelity-nav, exp-0008, exp-0011, issue-0004, ref-hexapod-research, exp-0012]
---

# 서보를 먼저 재고, 마찰은 낮추고, 노이즈는 키운다

저가 서보 로봇의 sim-to-real 실무는 네 단계로 수렴한다. **(1) 질량·치수와 액추에이터를 실측하고, (2) 그 값을 엔진의 액추에이터 모델에 넣고, (3) 측정값을 중심으로 좁게 무작위화하고, (4) 서보 단위 → 궤적 재생 → 과제 수준 순서로 검증한다.** ROSpider와 가장 가까운 사례(3.0 kg 버스 서보 6족 Spiderbot, Mini Pupper 2, Open Duck Mini)가 모두 같은 결론에 이른다. 격차의 대부분은 접촉 엔진이 아니라 **서보**에서 나온다. Mini Pupper 2에서는 해석적 PD 서보 모델의 관절 오차가 0.1~1.8 rad RMSE였고, 실측 기반 모델은 0.003~0.03 rad였다. 식별 없이 데이터시트만 쓴 Spiderbot은 실물 속도가 시뮬의 약 50 %, 이동 비용은 3.7~4.9배였다. 우리 시뮬에 가장 시급한 교정은 다섯 가지다. 질량(URDF 1.66 kg 대 공시 3.2 kg), 다리 토크 한계(약 1 N·m 대 HX-35H 데이터시트 2.45/3.43 N·m), 명령 전송 지연(현재 0 대 저가 서보 실측 76 ms 사례), 젠가 블록 마찰(1.2 대 실측 0.21), 블록 질량(16 g 대 실측 약 12.8 g)이다. 조사 중 기존 가정을 뒤집는 사실도 여럿 나왔다. Gazebo DART는 마찰을 **min**으로 합치므로 손가락 μ 2.0은 아무 효과가 없고, 손가락에 적은 kp·kd도 DART에서는 무시된다. HX-35H는 6~8.4 V가 아니라 **9~12.6 V** 서보다. Aurora 930은 Orbbec이 아니라 **Deptrum 구조광** 카메라다. MuJoCo Menagerie SO-101의 kp 998은 물리적으로 말이 안 되는 값이다. 현재 IMU 노이즈는 주요 후보 칩(MPU6050, QMI8658)보다 2~4배 조용하다. 아래 상수는 모두 실측·데이터시트·코드에서 선택·추정으로 구분했고, 실기체에서 재야 할 항목에는 측정 방법을 붙였다.

## 실무는 재고, 넣고, 측정값 중심으로 흔들고, 궤적으로 비교한다

소형 로봇 사례들은 비용 순으로 세 부류로 나뉜다. 가장 싼 방식은 **데이터시트 값에 넓은 무작위화**를 얹는 것이다. Spiderbot 저자들은 공식 시스템 식별을 하지 않았고, 격차의 원인으로 "드라이버 손실, 통신 오버헤드, 역기전력, 제조사 정격에 못 미치는 저가 하드웨어"를 꼽았다 ([Spiderbot, arXiv 2609.26989](https://arxiv.org/html/2609.26989v1)). 중간 방식은 **액추에이터마다 마찰·armature를 식별하고 좁게 무작위화**하는 것이다. Open Duck Mini v2의 MJCF에는 반올림되지 않은 서보 상수(kp 17.8, damping 0.60, frictionloss 0.052, armature 0.028)가 들어 있고 무작위화 폭은 ±10 % 수준으로 좁다. 다만 이 값이 BAM 식별 결과라는 절차 문서는 확인하지 못했다 ([Open Duck xmls](https://github.com/apirrone/Open_Duck_Playground/tree/main/playground/open_duck_mini_v2/xmls)). 가장 엄밀한 방식은 **지연을 실측하고 서보 모델을 학습**하는 것이다. Mini Pupper 2는 1~10 Hz 사인 위치 명령과 측정 위치를 상호상관해 **76 ms 고정 전송 지연**을 찾았다. 추종은 3 Hz를 넘으면 무너졌다. 이어 관절당 390 샘플로 MLP 서보 모델을 학습했다 ([arXiv 2607.26434](https://arxiv.org/html/2607.26434)). 지연 모델 없이는 배치가 실패하거나 손으로 맞출 파라미터가 6개 넘게 필요했다. 지연을 넣은 뒤에는 "하드웨어 스케일" 한 개(0.75)만 맞추면 됐다 (같은 출처).

| 사례 | 로봇·구동기 | 시뮬·주기 | 식별(sysid) | 무작위화 핵심 | 검증 지표 | 출처 |
|---|---|---|---|---|---|---|
| Spiderbot (2026 프리프린트) | 3.0 kg 6족, coxa SC15·femur ST3215, 2S 7.4 V | mjlab(MuJoCo-Warp), 50 Hz | 없음 (데이터시트) | 발 μ 0.3~1.2, 엔코더 바이어스 ±0.015 rad, 영점 ±0.035 rad, 기저 질량 ±1 kg, Kp·Kd ×0.8~1.2, armature ×0.25~2.0 | 이동 비용 시뮬 대 실물 0.96 대 3.54(평지), 실물 속도 약 50 % | [arXiv 2609.26989](https://arxiv.org/html/2609.26989v1) |
| Mini Pupper 2 (2026 프리프린트, 동료심사 전) | 약 $8 브러시 위치 서보, ESP32 직렬 | Isaac Lab 500 Hz, 정책 50 Hz, 실기 25 Hz | 사인 스윕 상호상관 지연 76 ms, MLP 서보 모델 | 지연 66~86 ms (측정값 ±10 ms) | 관절 RMSE: 해석 PD 0.1~1.8 rad, MLP 0.003~0.03 rad | [arXiv 2607.26434](https://arxiv.org/html/2607.26434) |
| Open Duck Mini v2 | 이족, Feetech STS3215 버스 서보 | MuJoCo Playground, 50 Hz / 물리 500 Hz | 식별값으로 보이는 MJCF 상수 (절차 미확인) | 바닥 μ 0.5~1.0, Kp ×0.9~1.1, 관절 영점 ±0.03 rad, 행동·IMU 지연 0~3 스텝 | 공개 지표 없음 | [joystick.py](https://raw.githubusercontent.com/apirrone/Open_Duck_Playground/main/playground/open_duck_mini_v2/joystick.py), [randomize.py](https://raw.githubusercontent.com/apirrone/Open_Duck_Playground/main/playground/common/randomize.py) |
| Stanford Pupper v3 | 사족 | MJX, 50 Hz / 물리 250 Hz | 언급 없음. IMU 지연 코드에 "TODO: Measure on pupper" | 바닥 μ 0.6~1.4, Kp ×0.75~1.25, Kd ×0.5~2.0, 질량·관성 ×0.7~1.3, 행동 지연 1스텝 확률 0.8 | 공개 지표 없음 | [pupperv3-mjx](https://github.com/Nate711/pupperv3-mjx/blob/main/pupperv3_mjx/domain_randomization.py) |
| Minitaur (RSS 2018) | 사족, 직접 만든 DC 모터 모델 | PyBullet, 실기 약 150~200 Hz(가변) | 분해·부품 계량·CoM 측정, 균일밀도 관성, 모터 마찰 실측, 지연 실측(PD 루프 3 ms, 상위 제어 15~19 ms) | 질량 80~120 %, 관성 50~150 %, 지연 0~40 ms, μ 0.5~1.25, 배터리 14~16.8 V | 성공률·보상·속도·기계 파워, 구성당 9회 | [Tan et al. 2018](https://arxiv.org/html/1804.10332v2) |
| Rhoban BAM (2024) | 서보 식별 벤치 (MX-64/106, 저장소에 STS3215·XL330 등) | MuJoCo·mjlab 런타임 컨트롤러 | 진자: 0.5/1/1.5 kg × 0.1/0.15/0.2 m, Kp 4~32, 궤적 4종, CMA-ES, 75/25 분할 | (식별 도구) | M1 대비 MAE 2.02~2.93배 감소, 2R 팔 재생 MAE 절반 | [BAM, arXiv 2410.08650](https://arxiv.org/html/2410.08650) |
| PACE (2025) | 로봇 전체 식별 | Isaac 계열, GPU 병렬 | 공중 처프 0.1~10 Hz 약 20 s, 관절당 armature·점성·쿨롱·위치 바이어스 + 전역 지연 1개 | 식별이 좋으면 동역학 무작위화 없이 과제 무작위화만 | 링크 관성이 틀리면 armature가 단일 구동기 값의 약 4배로 오염 | [PACE, arXiv 2509.06342](https://arxiv.org/html/2509.06342v1) |

이 사례들을 합치면 단계별 실무가 드러난다. **0단계는 질량과 형상이다.** Minitaur는 로봇을 분해해 치수를 재고 부품을 계량했으며 CoM을 찾고 관성은 균일밀도 가정으로 계산했다 ([Tan et al.](https://arxiv.org/html/1804.10332v2)). PACE의 경고가 순서를 정한다. 링크 관성이 틀린 채 식별하면 그 오차가 armature에 흡수된다 ([PACE](https://arxiv.org/html/2509.06342v1)). 그러니 질량을 고치기 전에 서보를 식별하면 안 된다. **1단계는 액추에이터 식별이다.** 지연은 사인 스윕 상호상관(Mini Pupper)이나 스텝 명령 폴링(BAM의 `measure_delay.py`, Minitaur의 한 스텝 스파이크)으로 재고, 마찰·armature는 진자 벤치와 CMA-ES로 맞춘다 ([BAM measure_delay.py](https://github.com/Rhoban/bam/blob/main/bam/dynamixel/measure_delay.py)). **2단계는 모델링이다.** 식별값을 MuJoCo `position` 액추에이터와 관절 damping·frictionloss·armature로, Isaac Lab에서는 `DCMotor`나 `DelayedPDActuator`로 옮긴다 ([Isaac Lab actuator_pd.py](https://github.com/isaac-sim/IsaacLab/blob/main/source/isaaclab/isaaclab/actuators/actuator_pd.py)). **3단계는 무작위화다.** 범위는 표준값을 복사하지 말고 측정값 중심으로 잡는다. Mini Pupper는 76 ms를 재고 66~86 ms로 흔들었다. Minitaur의 0~40 ms를 그대로 썼다면 실제 값을 아예 덮지 못했을 것이다. **4단계는 검증이다.** 서보 단위(스윕·스텝·진자 MAE), 로봇 단위(같은 관절 로그의 개루프 재생, 관절별 RMSE), 과제 단위(속도·이동 비용·성공률) 순으로 좁혀 간다. 공통 합격 기준은 없다. 보고된 수치는 상대값(MAE 2~3배 개선)이거나 과제 비율(속도 약 50 %)이다. Mini Pupper의 0.03 rad RMSE를 "좋은 서보 모델"의 기준선으로 쓰는 것은 이 보고서의 추론이다.

ROSpider에는 한 가지 차이가 있다. 보행은 강화학습 정책이 아니라 **50 Hz 스크립트 삼각보행**이다. 그래서 무작위화는 정책을 강건하게 만드는 도구가 아니라, 스크립트 보행과 밀기 전략이 현실적 산포 속에서도 통하는지 보는 **민감도 시험**이 된다. 반대로 서보 모델과 접촉 μ가 틀리면 스크립트 동작은 그 틀린 값에 맞춰 튜닝된다. 따라서 우선순위는 RL 사례보다 더 강하게 "실측 → 모델" 쪽에 있다.

## 서보 상수: Hiwonder는 토크와 속도만 공개하므로 나머지는 STS3215에서 빌려 온다

Hiwonder가 공개하는 것은 토크, 속도, 전류, 분해능뿐이다. 이득, 데드밴드, 백래시, 지연 수치는 어디에도 없다 ([Hiwonder HX-35H](https://www.hiwonder.com/products/hx-35h)). 그래서 실측된 대체재가 필요하다. 가장 가까운 것은 **Feetech STS3215**다. 크기가 같고(55 g 대 52 g) 12비트 버스 서보다. BAM, Open Duck, 벤치 시험(robonine)이 모두 이 서보를 측정하거나 식별했다. 먼저 바로잡을 사실이 있다. **HX-35H는 9~12.6 V 서보이고, 25 kg·cm(회전)·35 kg·cm(정지 최대)는 11.1 V 기준이다** ([Hiwonder HX-35H](https://www.hiwonder.com/products/hx-35h)). 6~8.4 V는 LX 계열(LX-16A, LX-224)의 범위다 ([Hiwonder LX-16A](https://www.hiwonder.com/products/lx-16a)). ROSpider 상품 페이지는 배터리를 11.1 V 6000 mAh로 공시한다(프로젝트 기록 기준, [ROSpider 상품](https://www.hiwonder.com/products/rospider)). 실제 팩 전압과 부하 시 전압 강하는 재지 않았다.

| 상수 | 값 (단위) | 대상 | 라벨 | 출처 |
|---|---|---|---|---|
| 공급 전압 | 9~12.6 V | HX-35H | 데이터시트 | [Hiwonder HX-35H](https://www.hiwonder.com/products/hx-35h) |
| 회전 토크 / 정지 최대 토크 | 25 / 35 kg·cm = 2.45 / 3.43 N·m (@11.1 V) | HX-35H | 데이터시트 (N·m 환산은 추정) | 같은 곳 |
| 속도 | 0.18 s/60° = 5.82 rad/s (@11.1 V) | HX-35H | 데이터시트 | 같은 곳 |
| 무부하 / 정지 전류 | 0.1 / 3 A | HX-35H | 데이터시트 | 같은 곳 |
| 정확도, 명령 분해능 | 0.3°, 0~1000 ↔ 0~240° (0.24°/단위 = 4.19 mrad) | HX-35H | 데이터시트 | 같은 곳, [LX 프로토콜 PDF](https://github.com/madhephaestus/lx16a-servo/blob/master/lx-16a%20LewanSoul%20Bus%20Servo%20Communication%20Protocol.pdf) |
| 서보 버스 보레이트 | 115200 bps | Hiwonder 버스 서보 | 데이터시트 | [Hiwonder HX-35H](https://www.hiwonder.com/products/hx-35h) |
| 이동 시간 인자 | 0~30000 ms, 목표까지 등속 이동 | LX/HX 프로토콜 | 데이터시트 | [LX 프로토콜 PDF](https://github.com/madhephaestus/lx16a-servo/blob/master/lx-16a%20LewanSoul%20Bus%20Servo%20Communication%20Protocol.pdf) |
| 토크 (회전 = 정지) | 20 kg·cm = 1.96 N·m, 0.18 s/60° (@11.1 V) | HTS-20H | 데이터시트 | [Hiwonder HTS-20H](https://www.hiwonder.com/products/hts-20h) |
| 잠금 토크 | 12 kg·cm = 1.18 N·m, 0.20 s/60° = 5.24 rad/s (@11.1 V) | HX-12H | 데이터시트 | [Hiwonder HX-12H](https://www.hiwonder.com/products/hx-12h) |
| 백래시 | 약 0.87° (사양 ≤0.5°) | STS3215 C018, 12 V | 실측 (다이얼 게이지, 86 mm 팔) | [robonine](https://robonine.com/testing-of-feetech-sts3215-servomotor-backlash-repeatability-and-torque/) |
| 펌웨어 데드존 | 10 카운트 ≈ 0.88° | STS3215 C018 | 실측 | 같은 곳 |
| 반복 정밀도 | ±0.17° | STS3215 C018 | 실측 | 같은 곳 |
| 정지 토크 | 약 35 kg·cm (사양 30) @12 V | STS3215 C018 | 실측 | 같은 곳 |
| kt / R / armature | 1.178 N·m/A / 2.48 Ω / 0.0261 kg·m² | STS3215 @7.4 V (BAM m1) | 실측 (피팅) | [BAM params](https://github.com/Rhoban/bam/tree/main/bam/params/feetech_sts3215_7_4V) |
| 쿨롱 / 점성 마찰 | 0.0515 N·m / 0.0599 N·m·s/rad | STS3215 (BAM m1) | 실측 (피팅) | 같은 곳 |
| 명령 지연 | 1.0 ms (m1), 4.9~5.0 ms (m4·m6) | STS3215 (BAM) | 실측 (피팅) | 같은 곳 |
| 최대 속도 (펌웨어 램프) | 5.07~5.29 rad/s | STS3215 (BAM) | 실측 (피팅) | 같은 곳 |
| armature / 쿨롱 마찰 | 0.0120 kg·m² / 0.0904 N·m | MX-64 (BAM m1) | 실측 (피팅) | [BAM params mx64](https://github.com/Rhoban/bam/tree/main/bam/params/mx64) |
| armature / 쿨롱 마찰 | 0.0266 kg·m² / 0.1035 N·m | MX-106 (BAM m1) | 실측 (피팅) | [BAM params mx106](https://github.com/Rhoban/bam/tree/main/bam/params/mx106) |
| 전 경로 전송 지연 | 76 ms (1~6 Hz 일정), 3 Hz 넘으면 추종 저하 | Mini Pupper 2 서보 + ESP32 | 실측 (사인 스윕) | [arXiv 2607.26434](https://arxiv.org/html/2607.26434) |
| 서보 PD 루프 / 상위 제어기 지연 | 3 ms / 15~19 ms | Minitaur | 실측 | [Tan et al.](https://arxiv.org/html/1804.10332v2) |
| 관절 위치 노이즈 | σ 0.101 rad (위치), 3.17 rad/s (차분 속도) | Mini Pupper 2 | 실측 | [arXiv 2607.26434](https://arxiv.org/html/2607.26434) |
| USB(FTDI) 지연 타이머 기본값 | 16 ms (1 ms로 변경 가능) | Dynamixel U2D2 | 데이터시트 (제조사 FAQ) | [DYNAMIXEL SDK FAQ](https://emanual.robotis.com/docs/en/software/dynamixel/dynamixel_sdk/faq/) |
| damping / armature / frictionloss / kp / forcerange | 0.60 / 0.028 / 0.052 / 17.8 N·m/rad / ±3.35 N·m | Open Duck `sts3215` | 코드에서 선택 | [joints_properties.xml](https://github.com/apirrone/Open_Duck_Playground/blob/main/playground/open_duck_mini_v2/xmls/joints_properties.xml) |
| 같은 항목 | 0.60 / 0.028 / 0.052 / **998.22** N·m/rad (kv 2.731) / ±2.94 N·m | Menagerie SO-101 `sts3215` | 코드에서 선택 | [so101.xml](https://github.com/google-deepmind/mujoco_menagerie/blob/main/robotstudio_so101/so101.xml) |
| 백래시 관절 | ±0.0087 rad (±0.5°) | Open Duck·SO-101 | 코드에서 선택 | 같은 두 파일 |
| Kp / Kd / 마찰 / armature / 토크·속도 한계 | 70 / 1.2 / 0.03 / 0.005 / 5.0 N·m, 10.5 rad/s | Mini Pupper 2 `DelayedPDActuatorCfg` | 코드에서 선택 ("보정됨") | [arXiv 2607.26434](https://arxiv.org/html/2607.26434) |

이 표에서 세 가지를 짚어야 한다. 첫째, **HX-35H 데이터시트는 내부적으로 맞지 않는다.** 정지 전류와 전압으로 계산하면 R ≈ 11.1/3 = 3.7 Ω, kt ≈ 3.43/3 = 1.14 N·m/A다. 이상적 DC 모터라면 무부하 속도가 11.1/1.14 ≈ 9.7 rad/s여야 하는데 사양은 5.82 rad/s다. "0.18 s/60°"가 부하 조건이거나 펌웨어 제한이거나, 아니면 정지 토크가 낙관적이라는 뜻이다(이 보고서의 계산). 따라서 데이터시트 토크·속도는 **상한**으로만 쓰고 부하 시험으로 확정해야 한다. 역기전력 감쇠 kt²/R은 약 0.35 N·m·s/rad로 계산된다(추정). 전압 의존성은 다른 서보들의 다전압 사양에서 보인다. XL430은 9 → 12 V에서 정지 토크 +50 %, 속도 +30 %였고, STS3215는 6 → 7.4 V에서 +18 %, +24 %였다 ([XL430 e-manual](https://emanual.robotis.com/docs/en/dxl/x/xl430-w250/), [Feetech STS3215 datasheet](https://core-electronics.com.au/attachments/uploads/sts3215-smart-servo-datasheet-translated.pdf)). 여기서 τ_stall과 ω_nl이 모두 대략 전압에 비례한다는 근사(±10~15 %)가 나오고, 3S 팩이 10.5 V로 떨어지면 HX-35H는 약 3.25 N·m, 5.5 rad/s가 된다(추정).

둘째, **같은 STS3215의 kp가 모델마다 55배 차이 난다.** Menagerie SO-101의 998.22는 Gregory119의 유도식에서 왔다. 그 식은 펌웨어 P가 **도 단위 오차에 곱해져 볼트를 낸다**고 가정하고, 권선 저항을 1 Ω으로 가정한다 ([Gregory119 README](https://github.com/Gregory119/RBE501-RL-arm-project/blob/main/gymnasium_env/README.md)). 이 kp에서는 2.94 N·m 한계에 닿는 오차가 2.94/998 ≈ 0.0029 rad, 즉 **0.17°**다. 서보가 사실상 뱅뱅 토크원처럼 움직인다는 뜻이다. BAM의 `to_mujoco` 공식(kp = error_gain·P·vin·max_pwm·kt/R)에 식별값을 넣으면 P=32에서 약 18.2 N·m/rad가 나온다. 이 값은 Open Duck의 17.8과 맞는다 ([BAM to_mujoco.py](https://github.com/Rhoban/bam/blob/main/bam/to_mujoco.py)). 이 경우 선형 구간은 약 9.5°다. **SO-101 값은 복사하지 말아야 한다.** Hiwonder 서보는 P 레지스터를 노출하지 않으므로 kp는 스텝·스윕 로그에 맞춰 피팅할 수밖에 없다. STS3215 규모(10~20 N·m/rad)에서 출발하는 것은 근거 없는 선택이다.

셋째, **armature를 0으로 두면 다리가 비현실적으로 빨리 반응한다.** STS3215·MX 계열 식별값은 0.011~0.027 kg·m²다. 0.026 kg·m²는 0.32 m 거리의 0.26 kg 점질량과 같은 관성이다. 소형 6족 다리에서는 링크 관성보다 클 수 있다(추정). BAM 공식에서 관절 damping은 점성 마찰 + kt²/R이다. STS3215에서는 0.06 + 0.56 = 0.62로, Open Duck·SO-101의 0.60과 맞는다 ([BAM to_mujoco.py](https://github.com/Rhoban/bam/blob/main/bam/to_mujoco.py)). 학파도 섞으면 안 된다. Menagerie ToddlerBot의 Dynamixel 클래스는 armature 0.002~0.008, damping 0.001~0.013으로 BAM보다 한두 자릿수 작다. 역기전력을 관절 damping이 아닌 다른 곳에서 처리하는 것으로 보인다(추정, [toddlerbot_2xc.xml](https://github.com/google-deepmind/mujoco_menagerie/blob/main/toddlerbot_2xc/toddlerbot_2xc.xml)).

지연은 세 층으로 나눠 모델링한다. (a) 호스트 → 보드 → 서보 전송, (b) Hiwonder 이동 시간 인자가 만드는 등속 램프, (c) 모터·기어 동역학이다. BAM이 피팅한 서보 자체 지연은 1~10 ms 수준이다. 시스템 전체 지연은 호스트 경로가 좌우하고, 저가 서보 로봇에서 실측된 유일한 전 경로 값이 76 ms다. 벤더 SDK를 보면 호스트는 보드에 **1 Mbps 직렬**로 여러 서보 위치를 한 패킷에 묶어 보내고, 패킷에는 공통 이동 시간(ms)이 하나 붙는다 (rospider 저장소 `ws/hiwonder_rospider/src/driver/ros_robot_controller/ros_robot_controller/ros_robot_controller_sdk.py`). 보드가 115200 bps 서보 버스로 이를 어떻게 나눠 보내는지는 확인하지 않았다. 서보당 10바이트 패킷을 따로 보낸다고 가정하면 18개에 약 16 ms가 든다(추정). 현재 Gazebo는 이 세 층 중 어느 것도 없다. gz_ros2_control 위치 인터페이스는 `속도 = K × 위치오차 × update_rate`로 속도를 직접 넣는 1차 지연계이고, 시정수는 T = 1/(K·f)다. K는 2 미만이어야 안정하고 1 미만이어야 진동이 없다 ([gz_ros2_control docs](https://github.com/ros-controls/gz_ros2_control/blob/rolling/doc/index.rst)). 우리 `ros2_controllers.yaml`에는 update_rate 250만 있고 `position_proportional_gain`은 설정 파일에서 찾지 못했다. 기본값 0.1이 쓰인다면 T = 1/(0.1×250) = **40 ms의 순수 1차 지연**이며 토크 포화·전송 지연은 없다(추정). 또 하나 볼 것이 있다. 0.18 s/60°로는 20 ms 한 틱에 최대 6.7°밖에 못 간다(계산). 보행 IK가 한 틱에 이보다 크게 움직이라고 하면 실물은 속도 제한에 걸린다. 시뮬에도 같은 속도 상한(5.8 rad/s)이 걸려 있어야 한다.

## 무작위화 범위는 대부분 선택값이고, 중심은 측정값이어야 한다

아래 범위는 한 줄을 빼면 모두 저자들이 고른 값이다. 소형 로봇들은 legged_gym 계열과 같은 항목을 흔들지만, 서보 로봇에는 두 가지가 더 있다. **명시적 지연**(50 Hz에서 0~3 스텝, 또는 실측 76 ms ±10 ms)과 **엔코더 바이어스·영점 오프셋**(±0.015~0.035 rad)이다. 대형 로봇 기본값을 그대로 쓰면 지연 범위가 실제 값을 덮지 못할 수 있다.

| 파라미터 | 값 (단위) | 프로젝트 | 라벨 | 출처 |
|---|---|---|---|---|
| 바닥·발 마찰 μ | 0.5~1.25 (legged_gym, Walk These Ways, Minitaur), 0.6~1.4 (Pupper v3), 0.5~1.0 (Open Duck), 0.3~1.2 (Spiderbot) — 무차원 | 여럿 | 코드에서 선택 | [legged_gym config](https://raw.githubusercontent.com/leggedrobotics/legged_gym/master/legged_gym/envs/base/legged_robot_config.py), [pupperv3 DR](https://github.com/Nate711/pupperv3-mjx/blob/main/pupperv3_mjx/domain_randomization.py), [Open Duck randomize.py](https://raw.githubusercontent.com/apirrone/Open_Duck_Playground/main/playground/common/randomize.py), [Spiderbot](https://arxiv.org/html/2609.26989v1), [Tan et al.](https://arxiv.org/html/1804.10332v2) |
| 기저 추가 질량 | ±1 kg (legged_gym 기본 꺼짐, Walk These Ways, Spiderbot 3.0 kg), ±0.1 kg (Open Duck) | 여럿 | 코드에서 선택 | 같은 곳, [WTW config](https://raw.githubusercontent.com/Improbable-AI/walk-these-ways/master/go1_gym/envs/base/legged_robot_config.py) |
| 링크·몸체 질량 배율 | ×0.8~1.2 (Minitaur, Spiderbot 다리), ×0.7~1.3 (Pupper v3), ×0.9~1.1 (Open Duck) | 여럿 | 코드에서 선택 | 같은 곳 |
| 관성 배율 | ×0.5~1.5 (Minitaur), ×0.7~1.3 (Pupper v3) | 여럿 | 코드에서 선택 | [Tan et al.](https://arxiv.org/html/1804.10332v2), [pupperv3 DR](https://github.com/Nate711/pupperv3-mjx/blob/main/pupperv3_mjx/domain_randomization.py) |
| CoM 이동 | x ±0.03 / y ±0.01 / z ±0.02 m (Pupper v3), ±0.05 m (Open Duck), xy ±0.025 / z ±0.03 m (Spiderbot), ±0.15 m (WTW, Go1) | 여럿 | 코드에서 선택 | 같은 곳 |
| Kp 배율 / Kd 배율 | 0.8~1.3 / 0.5~1.5 (WTW), 0.75~1.25 / 0.5~2.0 (Pupper v3), 0.8~1.2 (Spiderbot), 0.9~1.1 (Open Duck) | 여럿 | 코드에서 선택 | 같은 곳 |
| 모터 강도 | ×0.8~1.2 (Minitaur), ×0.9~1.1 (WTW) | 여럿 | 코드에서 선택 | 같은 곳 |
| 관절 마찰 / armature | 0~0.05 N·m (Minitaur), frictionloss ×0.9~1.1·armature ×1.0~1.05 (Open Duck), armature ×0.25~2.0 (Spiderbot) | 여럿 | 코드에서 선택 | 같은 곳 |
| 관절 영점·엔코더 바이어스 | ±0.03 rad (Open Duck qpos0), 영점 ±0.035 rad·엔코더 ±0.015 rad (Spiderbot) | 여럿 | 코드에서 선택 | 같은 곳 |
| 행동 지연 | 0~40 ms (Minitaur), 0~3 스텝 = 0~60 ms @50 Hz (Open Duck), 0 또는 1 스텝(확률 0.2/0.8, Pupper v3) | 여럿 | 코드에서 선택 | 같은 곳, [pupperv3 environment.py](https://github.com/Nate711/pupperv3-mjx/blob/main/pupperv3_mjx/environment.py) |
| 행동 지연 (측정 중심) | 33~43 스텝 @500 Hz = 66~86 ms | Mini Pupper 2 | 실측값 76 ms 중심 선택 | [arXiv 2607.26434](https://arxiv.org/html/2607.26434) |
| IMU 지연 | 0~3 스텝 (Open Duck), 0 또는 1 스텝 확률 0.5/0.5 (Pupper v3, "측정 안 함" 명시) | 여럿 | 코드에서 선택 | 같은 곳 |
| 제어 주기 | 3~20 ms 무작위 (Minitaur) | Minitaur | 코드에서 선택 | [Tan et al.](https://arxiv.org/html/1804.10332v2) |
| 배터리 전압 | 14.0~16.8 V | Minitaur | 코드에서 선택 | 같은 곳 |
| 관측 노이즈 | dof_pos 0.01 rad, dof_vel 1.5 rad/s, ang_vel 0.2 rad/s, gravity 0.05 (legged_gym, 균등) / 각속도 0.3 rad/s, 모터각 0.1 rad (Pupper v3) / 관절각 0.03~0.08 rad (Open Duck) | 여럿 | 코드에서 선택 | 같은 곳 |
| IMU 바이어스 / 노이즈 | ±0.05 rad / 0~0.05 rad | Minitaur | 코드에서 선택 | [Tan et al.](https://arxiv.org/html/1804.10332v2) |
| 밀기(외란) | 15 s마다 최대 1.0 m/s (legged_gym), 0.2 m/s·스텝당 확률 0.02 (Pupper v3), 5~10 s마다 (Open Duck) | 여럿 | 코드에서 선택 | 같은 곳 |
| 재무작위화 주기, 중력 오프셋 | 10 s, ±1 m/s² | WTW | 코드에서 선택 | [WTW config](https://raw.githubusercontent.com/Improbable-AI/walk-these-ways/master/go1_gym/envs/base/legged_robot_config.py) |
| 강건성 시험 | 추가 관측 지연 +160/+320 ms, 관절 가우시안 노이즈 σ ≈ 0.2 rad까지 | Mini Pupper 2 | 코드에서 선택 (시험) | [arXiv 2607.26434](https://arxiv.org/html/2607.26434) |

공통분모를 뽑으면 소형 로봇의 출발점이 나온다. 마찰 ~[0.5, 1.2], 링크 질량 ×[0.8, 1.2], CoM ±2~5 cm, Kp ×[0.8, 1.2], Kd ×[0.5, 2.0], 관절 영점 ±0.03 rad, 지연은 측정값 ±10 ms다(교집합 추론). 그러나 이 범위들은 **질량 오차 ±10~30 %를 가정**한다. 우리 URDF의 −48 %(1.66 대 3.2 kg)는 어떤 공개 범위로도 덮이지 않는다. 먼저 고쳐야 할 모델 오류다.

## 마찰은 엔진마다 합치는 규칙이 달라 같은 μ가 다른 힘이 된다

실측 젠가 마찰은 우리 값보다 훨씬 낮다. Kimura 등은 상용 젠가 블록 위에 1~16층(층당 3개)의 하중을 올리고 당기는 시험을 방향별로 18회씩 했다. 정지 마찰은 **폭 방향 0.211, 깊이 방향 0.216**이었고, "방향에 따른 차이가 없다"며 모델에 0.213을 썼다. 한 층의 질량은 **38.5 g**, 블록당으로 나누면 약 **12.8 g**이다 ([Kimura et al., IROS 2010](http://vigir.missouri.edu/~gdesouza/Research/Conference_CDs/IEEE_IROS_2010/data/papers/0312.pdf)). 같은 논문은 세트 사이 편차가 "상대적으로 크고" 같은 세트 안의 편차는 작다고 했다. 또 μ는 온도·습도로 변하므로 조작 직전에 재라고 권했다. 반면 핸드북의 일반 목재-목재 값은 0.25~0.5다 ([Engineering ToolBox](https://www.engineeringtoolbox.com/friction-coefficients-d_778.html)). 매끈하게 가공된 젠가 블록에 핸드북 상단값을 쓰면 두 배쯤 과대가 된다. 밀기의 산포도 크다. MIT 푸시 데이터셋에서 합판의 동마찰은 0.21~0.31이었고, 위치에 따른 표준편차가 0.024였으며, 100회 스캔 동안 0.28 → 0.24로 계속 닳았다. 같은 5 cm 밀기를 반복하면 최종 자세 표준편차가 8.1 mm, 4.2°였다 ([Yu et al. 2016](https://arxiv.org/abs/1604.04038)). 단일 μ로는 실물 밀기를 다 맞출 수 없다. 최소 ±20 %는 무작위화해야 한다.

| 쌍·항목 | 값 (무차원 μ, 또는 단위 명시) | 라벨 | 출처 |
|---|---|---|---|
| 젠가-젠가 정지 μ | 0.211 (폭 방향), 0.216 (깊이 방향), 모델값 0.213 | 실측 | [Kimura 2010](http://vigir.missouri.edu/~gdesouza/Research/Conference_CDs/IEEE_IROS_2010/data/papers/0312.pdf) |
| 젠가 한 층 질량 → 블록당 | 38.5 g → 약 12.8 g | 실측 (나눗셈은 추정) | 같은 곳 |
| 젠가 블록 질량 (검색 스니펫, 본문 미확인) | 약 11 g | 추정 | [arXiv 2103.09970](https://arxiv.org/pdf/2103.09970) |
| 목재-목재 건조 / 습윤 | 0.25~0.5 / 0.2 | 데이터시트 (핸드북) | [Engineering ToolBox](https://www.engineeringtoolbox.com/friction-coefficients-d_778.html) |
| 목재-금속 건조 | 0.2~0.6 (알루미늄은 표에 없음) | 데이터시트 (핸드북) | 같은 곳 |
| 고무-콘크리트 건조 / 습윤 | 0.6~0.85 / 0.45~0.75 | 데이터시트 (핸드북) | 같은 곳 |
| 실리콘 고무-매끈한 금속 | 0.5~1.0 정지, 0.4~0.8 운동 | 데이터시트 (업체 블로그, 신뢰 낮음) | [Eson](https://www.esonmaterial.com/blog/what-is-the-coefficient-of-friction-of-silicone-rubber-2527454.html) |
| 강철 물체 대 표면 동마찰 | ABS 0.12~0.23, Delrin 0.12~0.19, 합판 0.21~0.31, PU 0.22~0.51 | 실측 | [Yu et al. 2016](https://arxiv.org/abs/1604.04038) |
| 반복 밀기 최종 자세 σ (합판) | 8.1 mm, 4.2° | 실측 | 같은 곳 |
| 마모 추이 (합판, 100회) | 0.28 → 0.24 (−11.3 %, 계속 감소) | 실측 | 같은 곳 |

목재-PLA, 목재-ABS, 목재-알루미늄, 목재-실리콘/TPU, TPU 발-바닥재 조합은 1차 측정 자료를 찾지 못했다. 이 쌍들은 실물 기울임 시험이 유일한 출처다.

엔진 쪽에서 가장 중요한 발견은 **합산 규칙**이다. gz-physics dartsim에서 DART의 `DefaultContactSurfaceHandler`는 **μ = min(μA, μB)**를 방향별로 계산하고, 반발계수는 곱으로 합친다 ([DART ContactSurface.cpp v6.13.2](https://github.com/dartsim/dart/blob/v6.13.2/dart/constraint/ContactSurface.cpp)). 그러니 **손가락 μ 2.0은 블록 μ 1.2에 잘려 아무 효과가 없다.** 파지 마찰을 올리려면 블록 μ를 올려야 하고, 그러면 블록-블록·블록-바닥 마찰도 함께 오른다. dartsim은 SDF에서 `mu`, `mu2`, `slip1`, `slip2`, `fdir1`, 반발계수만 읽는다. **`kp`, `kd`, `soft_cfm`, `soft_erp`는 무시된다** ([gz-physics dartsim SDFFeatures.cc, ign-physics5](https://github.com/gazebosim/gz-physics/blob/ign-physics5/dartsim/src/SDFFeatures.cc)). 우리 손가락 매크로의 `kp 1e6`, `kd 1.0`도 효과가 없다는 뜻이다. 마찰 원뿔은 접선 두 방향의 상자(4면 피라미드)라서 대각선 방향 유효 μ는 최대 √2·μ다. 첫 접선은 n × fdir1이고, fdir1이 없으면 n × X 등 월드 축으로 떨어진다 ([DART ContactConstraint.cpp](https://github.com/dartsim/dart/blob/v6.13.2/dart/constraint/ContactConstraint.cpp)). 블록 긴 축에 fdir1을 맞춘 커밋(da6ae11)은 축 방향 밀기를 고쳤지만, 축에서 벗어난 밀기의 √2 효과는 남는다. 더 불편한 사실도 있다. Fortress 6.12 + DART에서 "경사면 μ가 큐브 운동에 영향을 주지 않고 움직이는 큐브의 μ만 먹힌다"는 버그가 열려 있었다 ([gz-sim#1722](https://github.com/gazebosim/gz-sim/issues/1722)). 우리 빌드에서 정적 바닥 μ가 실제로 반영되는지는 시험으로 확인해야 한다.

| 엔진 | 마찰 합산 | 원뿔 | 기본값 | 실무에서 고른 값 | 출처 |
|---|---|---|---|---|---|
| Gazebo Fortress, dartsim | min(μA, μB), 반발계수는 곱, μ < 1e-3이면 마찰 끔 | 상자(피라미드), fdir1 기준 2방향 | SDF `ode/mu` = `mu2` = 1, `fdir1` 0 0 0. DART 전역 ERP 0.01, 최대 오차복원속도 1e-3 m/s, CFM 1e-5 | 우리: 블록 1.2 + fdir1, 손가락 2.0, 바닥 기본 1.0, 지형 조각 0.8 | [DART ContactSurface.cpp](https://github.com/dartsim/dart/blob/v6.13.2/dart/constraint/ContactSurface.cpp), [sdformat surface.sdf](https://github.com/gazebosim/sdformat/blob/sdf12/sdf/1.9/surface.sdf) (라벨: 코드·문서) |
| Gazebo Harmonic, bullet-featherstone | `setFriction`, `setAnisotropicFriction(mu, mu2, 1)` | Bullet | SDF `bullet/friction` 1 | `<bullet>` 마찰이 "효과 없음" 이슈 미해결 | [bullet-featherstone SDFFeatures.cc](https://github.com/gazebosim/gz-physics/blob/gz-physics7/bullet-featherstone/src/SDFFeatures.cc), [gz-sim#3211](https://github.com/gazebosim/gz-sim/issues/3211) |
| MuJoCo 3.x | priority가 높은 쪽, 같으면 원소별 **max** | 기본 pyramidal, 권장 elliptic | `friction="1 0.005 0.0001"`, `solref="0.02 1"`, `impratio` 1, `noslip_iterations` 0, timestep 0.002 s | Robotiq 2F-85: elliptic, impratio 10, 패드 μ 0.6~0.7, solref 0.004, priority 1. robosuite: impratio 20, 패드 μ 2, condim 4 | [MuJoCo Modeling](https://mujoco.readthedocs.io/en/stable/modeling.html), [2f85.xml](https://github.com/google-deepmind/mujoco_menagerie/blob/main/robotiq_2f85/2f85.xml), [robosuite panda_gripper.xml](https://github.com/ARISE-Initiative/robosuite/blob/master/robosuite/models/assets/grippers/panda_gripper.xml) (코드에서 선택) |
| Isaac Sim / Lab (PhysX 5) | 기본 average. 쌍의 모드는 두 재질 모드 중 **enum이 큰 쪽**(average < min < multiply < max) | PhysX 패치 마찰 | μs = μd = 0.5, 반발 0, TGS, dt 1/60 s, friction_correlation_distance 0.025 m | Lift·Stack: dt 0.01 s, correlation 0.00625 m, 물체 반복 16/1. 보행: 지형 1.0 multiply, 로봇 0.8/0.6. ManiSkill3: μ 0.3, contact_offset 0.02 m | [Isaac Lab physics_materials_cfg.py](https://github.com/isaac-sim/IsaacLab/blob/main/source/isaaclab/isaaclab/sim/spawners/materials/physics_materials_cfg.py), [PxCombineMode](https://nvidia-omniverse.github.io/PhysX/physx/5.4.1/_api_build/structPxCombineMode.html), [stack_env_cfg.py](https://github.com/isaac-sim/IsaacLab/blob/main/source/isaaclab_tasks/isaaclab_tasks/manager_based/manipulation/stack/stack_env_cfg.py), [velocity_env_cfg.py](https://github.com/isaac-sim/IsaacLab/blob/main/source/isaaclab_tasks/isaaclab_tasks/manager_based/locomotion/velocity/velocity_env_cfg.py) |

min 규칙은 불편하지만 쓸모도 있다. 바닥 μ를 높게(1.0) 두면 쌍마다 낮은 쪽이 이기므로 **물체마다 자기 μ를 가질 수 있다.** 발 μ 0.8이면 발-바닥이 0.8이 되고, 블록 μ 0.3이면 블록-바닥·블록-블록·손가락-블록이 모두 0.3이 된다. 블록-블록과 블록-바닥을 따로 줄 수는 없다. 이것이 DART의 한계이고, #1722가 우리 빌드에서도 재현되면 이 설계도 무너진다. MuJoCo로 옮길 때는 반대로 max 규칙이므로 패드 μ 2가 블록-바닥 마찰을 올리지 않는다. 쥐기에는 elliptic 원뿔, impratio 10~20, 패드 `condim="4"`, `priority="1"`이 표준 조합이다. 그래도 미끄러지면 `noslip_iterations` 1~3을 켠다 ([MuJoCo modeling.rst](https://github.com/google-deepmind/mujoco/blob/main/doc/modeling.rst)). Isaac에서는 기본 friction_correlation_distance 25 mm가 25 mm × 15 mm 젠가 면만큼 크므로, 조작 과제처럼 6.25 mm로 줄여야 한다. 또 한 재질만 multiply나 max로 바꿔도 그 재질이 들어간 모든 쌍이 조용히 바뀐다.

## 센서 노이즈: 현재 IMU 값은 주요 후보 칩보다 2~4배 조용하다

gz-sim의 노이즈는 **샘플마다** 더해지며 밀도(/√Hz) 입력이 없다. 그래서 데이터시트 밀도를 update_rate에서의 샘플 σ로 바꿔야 한다. Kalibr·PX4 관례는 σ_d = ND·√f다 ([Kalibr IMU Noise Model](https://github.com/ethz-asl/kalibr/wiki/IMU-Noise-Model), [PX4 gazebo_imu_plugin.cpp](https://github.com/PX4/PX4-SITL_gazebo-classic/blob/main/src/gazebo_imu_plugin.cpp)). 코드에서 두 가지를 주의해야 한다. `bias_mean`은 시작할 때 **부호가 무작위로 뒤집힌다.** 그리고 `dynamic_bias_stddev`는 가우스-마르코프 과정의 구동 σ이지 정상상태 σ가 아니다 ([gz-sensors GaussianNoiseModel.cc](https://github.com/gazebosim/gz-sensors/blob/gz-sensors8/src/GaussianNoiseModel.cc)). 깊이 카메라와 라이다는 모든 픽셀·빔에 **상수 σ 하나**만 준다. 거리 의존 σ나 드롭아웃은 넣을 수 없다 ([DepthCameraSensor.cc](https://github.com/gazebosim/gz-sensors/blob/gz-sensors8/src/DepthCameraSensor.cc), [Lidar.cc](https://github.com/gazebosim/gz-sensors/blob/gz-sensors8/src/Lidar.cc)).

| 센서·항목 | 값 (단위) | 250 Hz 샘플 σ 환산 | 라벨 | 출처 |
|---|---|---|---|---|
| MPU6050 자이로 밀도 | 0.005 °/s/√Hz | 1.38e-3 rad/s | 데이터시트 | [PS-MPU-6000A](https://cdn.sparkfun.com/datasheets/Components/General%20IC/PS-MPU-6000A.pdf) |
| MPU6050 자이로 ARW (Allan, 1 h 정지) | 0.0091~0.0100 °/s/√Hz (데이터시트의 약 1.8~2배) | 2.6e-3 rad/s | 실측 | [Sensors 2020, PMC7506677](https://pmc.ncbi.nlm.nih.gov/articles/PMC7506677/) |
| MPU6050 자이로 바이어스 불안정성 | 0.0013~0.0024 °/s (≈2~4e-5 rad/s) | (짧은 에피소드에서는 무시 가능) | 실측 | 같은 곳 |
| MPU6050 가속도 밀도, 초기 zero-g | 400 µg/√Hz, X/Y ±50 mg | 0.062 m/s² | 데이터시트 | [PS-MPU-6000A](https://cdn.sparkfun.com/datasheets/Components/General%20IC/PS-MPU-6000A.pdf) |
| QMI8658A 자이로 / 가속도 밀도 | 13 mdps/√Hz / 150 µg/√Hz, 초기 오프셋 ±10 dps·±100 mg | 3.6e-3 rad/s / 0.023 m/s² | 데이터시트 | [QMI8658A (Waveshare 미러)](https://files.waveshare.com/upload/5/5f/QMI8658A_Datasheet_Rev_A.pdf) |
| QMI8658C 자이로 / 가속도 밀도 | 15 mdps/√Hz / 200 µg/√Hz | 4.1e-3 rad/s / 0.031 m/s² | 데이터시트 (검색 스니펫) | [QST QMI8658C](https://www.qstcorp.com/upload/pdf/202210/13-52-27%20QMI8658C%20Datasheet%20Rev%20A%20(1).pdf) |
| BMI088 자이로 / 가속도 | 0.014 °/s/√Hz / 190 µg/√Hz | 3.9e-3 rad/s / 0.029 m/s² | 데이터시트 | [Bosch BMI088](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmi088-ds001.pdf) |
| ICM-20948 자이로 / 가속도 | 0.015 dps/√Hz / 230 µg/√Hz | 4.1e-3 rad/s / 0.036 m/s² | 데이터시트 | [ICM-20948 DS](https://cdn.sparkfun.com/assets/7/f/e/c/d/DS-000189-ICM-20948-v1.3.pdf) |
| 저가 센서 보정 배율 | 데이터시트 값 ×10 이상 필요할 수 있음 | — | 문서 권고 | [Kalibr wiki](https://github.com/ethz-asl/kalibr/wiki/IMU-Noise-Model) |
| TurtleBot3 시뮬 IMU | 200 Hz, 자이로 2e-4 rad/s, 가속도 1.7e-2 m/s², 바이어스 없음 | — | 코드에서 선택 | [turtlebot3 model.sdf](https://github.com/ROBOTIS-GIT/turtlebot3_simulations/blob/main/turtlebot3_gazebo/models/turtlebot3_burger/model.sdf) |
| rotors (ADIS16448) 켤 때 바이어스 σ | 자이로 8.73e-3 rad/s, 가속도 0.196 m/s², τ 1000/300 s | — | 코드에서 선택 | [rotors gazebo_imu_plugin.h](https://github.com/ethz-asl/rotors_simulator/blob/master/rotors_gazebo_plugins/include/rotors_gazebo_plugins/gazebo_imu_plugin.h) |
| LD19 거리 σ / 정확도 | 10 mm / ±45 mm (0.3~12 m, 반사율 70 %, 100회 평균) | — | 데이터시트 (스니펫) | [LD19 datasheet v2.6](https://www.ldrobot.com/images/2023/05/23/LDROBOT_LD19_Datasheet_EN_v2.6_Q1JXIRVq.pdf) |
| LD19 측정률 / 회전 | 4500 Hz / 10 Hz → 450 점, 0.8° | — | 데이터시트 | [Waveshare LD19 wiki](https://www.waveshare.com/wiki/DTOF_LIDAR_LD19) |
| TurtleBot3 시뮬 라이다 | σ 0.01 m (실물 LDS-01은 ±3.5~5 %) | — | 코드에서 선택 | [turtlebot3 model.sdf](https://github.com/ROBOTIS-GIT/turtlebot3_simulations/blob/main/turtlebot3_gazebo/models/turtlebot3_burger/model.sdf) |
| Aurora 930 깊이 정밀도 / 정확도 | 3 mm @0.5 m, 7 mm @1 m / 8 mm @1 m, 구조광, 기선 40 mm | — | 데이터시트 | [Deptrum Aurora 930](https://www.deptrum.com/en/site/product_details/318) |
| Aurora 930 (Hiwonder 문서) | 깊이 30~300 cm, 640×400 @5~15 fps, FOV 71°×46° | — | 데이터시트 | [Hiwonder Aurora930-Pro docs](https://docs.hiwonder.com/projects/Aurora930-Pro/en/latest/docs/1.Introduction_to_Depth_Camera.html) |
| Kinect v1 축방향 노이즈 | σz = 0.0012 + 0.0019·(z−0.4)² m | — | 실측 | [Nguyen et al. 2012](https://users.cecs.anu.edu.au/~nguyen/papers/conferences/Nguyen2012-ModelingKinectSensorNoise.pdf) |
| legged_gym 관측 노이즈 | ang_vel ±0.2 rad/s, gravity ±0.05, dof_pos ±0.01 rad (균등) | — | 코드에서 선택 | [legged_gym config](https://github.com/leggedrobotics/legged_gym/blob/master/legged_gym/envs/base/legged_robot_config.py) |

우리 자이로 σ 1e-3 rad/s(250 Hz)를 밀도로 되돌리면 6.3e-5 rad/s/√Hz, 즉 **0.0036 °/s/√Hz**다. MPU6050 데이터시트보다 조용하고, MPU6050 실측보다 약 2.6배, QMI8658 계열보다 약 4배 조용하다. 이보다 조용한 것은 2차 출처로만 확인한 ICM-42688-P(2.8 mdps/√Hz) 정도다 ([UnmannedTech](https://www.unmannedtechshop.co.uk/blogs/knowledge-base/understanding-gyroscopes-mpu6000-vs-icm42688)). 가속도 σ 0.02 m/s²도 밀도로는 약 129 µg/√Hz라서 ICM-42688 급(2차 출처 70 µg/√Hz)을 빼면 모든 후보보다 낮다. 실기체 IMU 칩은 아직 확인되지 않았다. 따라서 가장 보수적인 믿을 만한 후보(MPU6050 실측·QMI8658C 급)에 맞추는 것이 안전하다. 250 Hz에서 자이로 3e-3~4e-3 rad/s, 가속도 0.03~0.06 m/s²다. 5개 평균 뒤 50 Hz 출력은 각각 √5로 줄어 1.3e-3~1.8e-3 rad/s가 된다(환산). 다만 칩 내부 DLPF가 실제 샘플 rms를 정하므로 이 관례에는 ×√2~×2의 불확실성이 있다. 정지 로그로 확정해야 한다. 한편 legged RL의 ±0.2 rad/s 각속도 노이즈는 칩 노이즈의 30~100배다. 이것은 칩이 아니라 진동과 상태 추정 오차를 흉내 내는 값이다.

LD19의 현재 σ 0.02 m는 데이터시트 σ(10 mm)의 두 배다. ±45 mm 계통 오차를 어느 정도 덮는 보수적 선택으로 유지할 만하다. 라이다가 정말 빠뜨리고 있는 것은 σ가 아니다. 10 Hz 한 바퀴 동안 첫 점과 끝 점 사이에 **100 ms 시간차**가 생긴다(환산). 6족이 yaw로 돌 때 이 스캔 왜곡이 중요하다. 깊이 카메라는 현재 노이즈가 **0**이다. Deptrum 사양의 두 점을 σ(z) = a + b·z²에 맞추면 a = 1.67 mm, b = 5.33 mm/m²이고, 파지 거리 0.3~0.6 m에서 약 2~4 mm가 된다. 1 m 밖으로의 외삽은 검증되지 않았다(추정). gz에서는 상수 σ만 가능하므로 당장은 0.003 m를 넣고, z 의존 σ와 경계 드롭아웃은 후처리 노드로 넣는 것이 맞다.

## 우리 시뮬에 넣을 값과 실측 순서

아래 표는 현재 값(rospider 저장소 `ws/src/rospider_sim/urdf/rospider_gazebo.urdf.xacro`, `worlds/rospider_room.sdf`, `tools/make_sim_urdf.py`, `config/ros2_controllers.yaml` 기준)을 권장값과 나란히 놓은 것이다. 우선순위 P0은 결과를 크게 틀리게 만드는 모델 오류이고, P1은 충실도 개선, P2는 강건성 시험용이다. "실측 필요" 열이 비어 있지 않은 권장값은 모두 **실측 전 임시값**이다.

| 항목 | 현재 시뮬 값 | 권장값 | 근거 | 우선순위 | 실측 필요 / 방법 |
|---|---|---|---|---|---|
| 로봇 총질량 | URDF 1.66 kg (배터리·컨트롤러 링크 없음, 다리 전체 0.424 kg < 서보 18개 0.936 kg) | 실측 총질량. 공시 3.2 kg은 Ultimate 등급 기준이며 Kit 등급은 미확인 | Minitaur 계량 절차 ([Tan](https://arxiv.org/html/1804.10332v2)). 관성 오류는 식별값을 오염시킴 ([PACE](https://arxiv.org/html/2509.06342v1)) | **P0** (서보 식별보다 먼저) | 필요: 전체와 분리 가능한 부품(다리, 팔, 배터리, 라이다, 카메라, 컨트롤러)을 계량. 두 축 칼날 균형으로 CoM. 관성은 CAD 균일밀도 |
| 다리 관절 effort | 약 1 N·m | 2.45 N·m (연속, 회전 토크), 포화 3.43 N·m. 배터리 강하 시 ×V/11.1 | HX-35H @11.1 V ([Hiwonder](https://www.hiwonder.com/products/hx-35h)). 데이터시트 내부 불일치로 **상한**으로만 취급 | **P0** | 필요: 알려진 추를 알려진 팔 길이에 매달아 버티는 최대 하중. 부하 중 팩 전압 기록 |
| 다리·팔 velocity | 팔 5.8 rad/s, 다리는 원본 URDF 값 | 5.8 rad/s (HX-35H, HTS-20H), HX-12H 관절이면 5.2 rad/s | 데이터시트. 20 ms 틱당 최대 6.7° (계산) | P1 | 필요: 무부하 큰 스텝의 최대 각속도 |
| 팔 effort | 1.96 N·m (HTS-20H로 가정) | 관절별 서보 모델 확인 후 HTS-20H 1.96, HX-12H 1.18 N·m | HX-12H 관절에 1.96을 쓰면 66 % 과대 ([HX-12H](https://www.hiwonder.com/products/hx-12h)) | P1 | 필요: 팔 서보 라벨 사진 또는 ID별 모델 읽기 |
| 그리퍼 effort | 0.98 N·m (한 서보를 두 손가락이 나눈다는 추정) | 서보 모델 확인 전까지 유지. HX-12H라면 같은 분배 가정에서 손가락당 약 0.59 N·m | 추정 | P1 | 필요: 그리퍼 서보 모델. 수하물 저울로 블록 쥔 상태의 미끄럼 힘 |
| 명령 전송 지연 | 0 (gz_ros2_control 1차 지연만, 이득 미설정 시 T ≈ 40 ms로 추정) | 명령 경로에 지연 노드 + Hiwonder 이동시간 램프. 실측 전 사전값 20~80 ms, 실측 후 측정값 ±10 ms | Mini Pupper 76 ms 실측·±10 ms 무작위화 ([arXiv 2607.26434](https://arxiv.org/html/2607.26434)). 하한 20 ms는 근거 없는 추정 | **P0** | 필요: 다리 하나 공중에서 0.5~5 Hz 사인 스윕, 명령과 읽은 위치 상호상관 |
| 관절 armature / damping / frictionloss | 0 / 0 / 0 (URDF `<dynamics>` 없음) | 다리(HX-35H) armature 0.02~0.03 kg·m², damping 0.35~0.6 N·m·s/rad, frictionloss 0.05~0.1 N·m. 팔 소형 서보는 armature 0.01~0.02 (추측) | STS3215 식별값 차용 ([BAM params](https://github.com/Rhoban/bam/tree/main/bam/params/feetech_sts3215_7_4V), [Open Duck](https://github.com/apirrone/Open_Duck_Playground/blob/main/playground/open_duck_mini_v2/xmls/joints_properties.xml)). 식별 전까지 ±30~50 % | P1 | 필요: BAM식 진자 벤치(HX-35H 한 개, 추 0.5~1 kg, 팔 0.1~0.2 m, 궤적 4종, CMA-ES) |
| 명령 양자화 / 백래시 | 없음 | 명령을 0.24°로 반올림, 선택적 ±0.5° 백래시 관절 | 프로토콜 0.24°/단위 ([LX 프로토콜](https://github.com/madhephaestus/lx16a-servo/blob/master/lx-16a%20LewanSoul%20Bus%20Servo%20Communication%20Protocol.pdf)), STS3215 실측 0.87° ([robonine](https://robonine.com/testing-of-feetech-sts3215-servomotor-backlash-repeatability-and-torque/)) | P1 | 필요: 다이얼 게이지나 카메라로 끝단 유격 측정 |
| 젠가 블록 질량 | 16 g | 계량값. 문헌값 약 12.8 g | Kimura 층당 38.5 g ([IROS 2010](http://vigir.missouri.edu/~gdesouza/Research/Conference_CDs/IEEE_IROS_2010/data/papers/0312.pdf)) | **P0** (싸고 즉시) | 필요: 블록 10개를 한꺼번에 저울에 달아 평균. 세트 간 편차가 크다는 보고가 있음 |
| 젠가 블록 μ (DART에서 블록-블록·블록-바닥·손가락-블록 모두 결정) | 1.2 + fdir1 | 0.3 (무작위화 0.2~0.5) | 젠가-젠가 실측 0.21 ([Kimura](http://vigir.missouri.edu/~gdesouza/Research/Conference_CDs/IEEE_IROS_2010/data/papers/0312.pdf)), 핸드북 목재 0.25~0.5, 합판 산포 ±20 % ([Yu](https://arxiv.org/abs/1604.04038)) | **P0** (밀기 결과 해석에 필요) | 필요: 기울임 시험 μs = tanθ (블록-블록, 블록-실제 바닥재, 블록-손가락), 쌍마다 10회 |
| 손가락 μ, kp·kd | μ 2.0, kp 1e6, kd 1.0 | μ는 블록 μ 이상이면 무관(DART min). kp·kd는 dartsim이 무시하므로 지우거나 "효과 없음" 주석 | [DART ContactSurface.cpp](https://github.com/dartsim/dart/blob/v6.13.2/dart/constraint/ContactSurface.cpp), [dartsim SDFFeatures.cc](https://github.com/gazebosim/gz-physics/blob/ign-physics5/dartsim/src/SDFFeatures.cc) | P1 (오해 제거) | 선택: 패드 재질 μ 기울임 시험 (MuJoCo·Isaac 이식 때 필요) |
| 바닥 μ | 기본 1.0 (방), 지형 조각 0.8 | 바닥은 높게(1.0) 두고 발 링크 μ 0.8, 블록 μ 0.3으로 쌍별 값 확보 | min 규칙. Isaac Lab 보행 기본 유효 0.8/0.6 ([velocity_env_cfg.py](https://github.com/isaac-sim/IsaacLab/blob/main/source/isaaclab_tasks/isaaclab_tasks/manager_based/locomotion/velocity/velocity_env_cfg.py)), 고무-콘크리트 0.6~0.85 | P1 | 필요: 발 끝 재질 확인 뒤 실제 바닥에서 기울임 시험. 시뮬에서 바닥 μ가 반영되는지 경사면 시험 ([gz-sim#1722](https://github.com/gazebosim/gz-sim/issues/1722)) |
| 파지 보조 | DetachableJoint | 배치 정확도 시험에는 유지. 파지 성공률은 "낙관적"으로 표시하고, 보조를 끈 실행(블록 μ 실측값, effort 실측값)을 한 번은 병행 | 부착 조인트 파지는 너무 쉬움 ([grasp-fix wiki](https://github.com/jenniferBuehler/gazebo-pkgs/wiki/The-Gazebo-grasp-fix-plugin)) | P1 | 필요: 실물 파지 성공률 N회 |
| IMU 자이로 σ (250 Hz) | 0.001 rad/s | 3e-3~4e-3 rad/s (50 Hz 평균 뒤 1.3~1.8e-3). 강건성 시험은 ×2~3 | MPU6050 실측·QMI8658 급 ([PMC7506677](https://pmc.ncbi.nlm.nih.gov/articles/PMC7506677/), [QMI8658A](https://files.waveshare.com/upload/5/5f/QMI8658A_Datasheet_Rev_A.pdf)) | P1 | 필요: 칩 확인(보드 실크 사진 또는 WHO_AM_I), 30분 이상 정지 로그로 축별 σ. 시간이 되면 2~3 h allan_variance_ros |
| IMU 자이로 바이어스 | 0.001 ± 0.0005 rad/s (시작 시 부호 무작위) | 정지 로그에서 imu_calib 뒤 잔차로 교체. 그전까지 유지 | 출처 없는 선택값. 보정 전 원시 ZRO는 ±1~20 °/s (칩별 데이터시트) | P2 | 필요: 같은 정지 로그의 평균 |
| IMU 가속도 σ / 바이어스 | 0.02 m/s² / 0.01 ± 0.005 m/s² | σ 0.03~0.06 m/s². 바이어스는 실측 잔차로 교체 | 후보 칩 데이터시트 (위 표) | P1 | 필요: 같은 정지 로그 |
| IMU 주기 | 250 Hz → 5개 평균 → 50 Hz | 유지 (5개 평균은 백색 노이즈를 √5 = 2.24배 줄이고 약 8 ms 군지연을 더함) | 환산 | — | 선택: 실기체 50 Hz 출력의 σ와 비교 |
| LD19 거리 σ | 0.02 m | 유지 (데이터시트 σ 0.01 m의 2배, 보수적). 드롭아웃 1~5 %와 스캔 100 ms 왜곡은 후처리 노드로 | [LD19 datasheet](https://www.ldrobot.com/images/2023/05/23/LDROBOT_LD19_Datasheet_EN_v2.6_Q1JXIRVq.pdf). 드롭아웃 비율은 근거 없는 추정 | P2 | 선택: 고정 벽 앞 정지 스캔 1분의 빔별 σ |
| 깊이 카메라 노이즈 | 0 (0.3~3.0 m 클립만) | 당장 가우시안 σ 0.003 m. 이후 후처리로 σ(z) = 1.67 mm + 5.33 mm·z², 경계 1~3 px 제거, 픽셀 0.5~2 % 드롭 | Deptrum 사양 두 점 맞춤 ([Deptrum](https://www.deptrum.com/en/site/product_details/318)). 드롭 비율은 추정 | P1 | 필요: 평판을 0.3/0.5/1.0 m에 두고 깊이 σ 측정 |
| 무작위화 (민감도 시험용) | 없음 | 블록 μ 0.2~0.5, 발 μ 0.5~1.0, 몸체 질량 ±10 %, CoM ±2 cm (팔 자세로 이동), 서보 영점 ±0.03 rad, 지연 = 측정값 ±10 ms | 소형 로봇 공통분모 (위 표) | P2 | 질량·지연 실측 뒤에만 의미 있음 |

측정은 다섯 가지면 되고, 진자용 팔 하나를 3D 프린트하는 것 말고는 특수 장비가 필요 없다. 순서는 PACE와 Minitaur가 보여 준 대로 질량이 먼저다. 합격 기준 열은 문헌에서 끌어낸 이 보고서의 제안값이다.

| 순서 | 측정 | 방법 | 준비물 | 산출 → 시뮬 반영 위치 | 합격 기준 |
|---|---|---|---|---|---|
| 1 | 질량·CoM | 전체와 부품별 계량, 두 축 칼날 균형으로 CoM, 블록 10개 합산 계량 | 주방 저울(1 g), 자 | URDF `<inertial>`, 블록 `<mass>` | 시뮬 총질량 = 실측 ±2 % |
| 2 | 서보 지연·대역 | 다리 하나를 공중에 들고 0.5~5 Hz 사인 위치 명령. `bus_servo_read_position`으로 읽은 위치와 상호상관. 부하 유무 둘 다 ([Mini Pupper 방식](https://arxiv.org/html/2607.26434)). 스텝 명령 + 최대 속도 폴링으로 보강 ([BAM measure_delay](https://github.com/Rhoban/bam/blob/main/bam/dynamixel/measure_delay.py)) | 로봇, 로그 스크립트 | 지연 노드 값, 속도 상한, 1차 시정수 | 시뮬 재생 관절 RMSE ≤ 0.03 rad (Mini Pupper 기준선에서 추론) |
| 3 | 서보 마찰·armature·kp | BAM 진자 벤치: HX-35H 하나에 0.5~1 kg 추, 팔 0.1~0.2 m, 궤적 4종, 75/25 분할, CMA-ES ([BAM](https://arxiv.org/html/2410.08650)) | 서보 1개, 추, 3D 프린트 팔 | armature, damping, frictionloss, kp, forcerange | 검증 25 %에서 MAE가 M1 대비 개선 |
| 4 | IMU 정지 로그 | 로봇을 켜고 움직이지 않게 30분 이상 `/imu` 원시 기록(Madgwick 전). 축별 평균(바이어스)과 표준편차(50 Hz). 가능하면 2~3 h Allan ([allan_variance_ros](https://github.com/ori-drs/allan_variance_ros)) | 로봇 | 자이로·가속도 `stddev`, `bias_mean` | 시뮬 50 Hz 출력 σ = 실측 ±20 % |
| 5 | 기울임 마찰 | 판 위에 블록을 놓고 천천히 기울여 미끄러지기 시작하는 각 θ에서 μs = tanθ. 블록-블록, 블록-실제 바닥재, 블록-손가락 패드, 발 끝-바닥 각 10회 ([Yu et al. 가변 경사법](https://arxiv.org/abs/1604.04038)). 끝나면 20회 이상 같은 밀기를 실물과 시뮬에서 반복해 최종 자세 평균·σ 비교 | 판, 각도기(스마트폰) | 블록·발·바닥 `mu` | 밀기 최종 자세 평균 차 < 실물 σ |

## 결론

조사에서 가장 쓸모 있는 교훈은 상수 하나하나보다 **"무엇을 기준으로 흔드느냐"**였다. 공개된 무작위화 범위는 거의 모두 저자의 선택값이고, 그 중심은 저자들이 쓰던 로봇의 규모에 맞춰져 있다. 측정된 76 ms 지연 앞에서 0~40 ms 범위는 무력하고, −48 % 질량 오차 앞에서 ±20 % 질량 무작위화도 무력하다. ROSpider에 필요한 것은 더 넓은 무작위화가 아니라 **다섯 번의 싼 측정**이다. 그 측정이 무작위화의 중심을 옮긴다. 이 로봇은 스크립트 보행을 쓰므로 틀린 서보·마찰 모델에 동작이 그대로 튜닝된다는 점에서 RL 로봇보다 위험이 오히려 크다.

두 번째 교훈은 엔진이 조용히 값을 버린다는 것이다. DART의 min 합산은 손가락 μ 2.0을, dartsim SDF 파서는 kp·kd를, gz 센서 모델은 거리 의존 노이즈를 버린다. Fortress의 정적 바닥 μ가 무시될 수 있다는 미해결 버그도 있다. 그러니 파라미터를 바꾼 뒤에는 **효과가 실제로 나타나는지 한 번 시험하는 절차**(경사면 미끄럼, 정지 탑 방치, 멈춘 관절의 effort 읽기)를 값 변경과 한 묶음으로 다뤄야 한다. 블록 μ를 실측 수준(약 0.3)으로 내리면 Gazebo 파지는 DetachableJoint 없이는 거의 확실히 실패할 것이다. 그것은 퇴보가 아니다. 시뮬의 파지 성공이 지금까지 얼마나 보조에 기대 왔는지를 드러내는 정직한 신호다.
