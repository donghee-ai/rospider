---
id: log-changelog
title: 원장
type: log
status: active
updated: 2026-11-14
tags: [changelog, ledger]
related: [doc-rules, index-root]
---

# CHANGELOG

프로젝트 원장. 무엇이 언제 들어오고 빠졌는지 여기 하나로 본다.

형식은 [Keep a Changelog](https://keepachangelog.com/ko/1.1.0/)를 따른다.
버전은 `vMAJOR.MINOR.PATCH` ([CONTRIBUTING.md](CONTRIBUTING.md) 4절).
작성 규칙은 [규칙.md](규칙.md) 참조.

**PR을 머지할 때 작성자가 `[Unreleased]`에 한 줄 추가한다.**
뺀 기능은 왜 뺐는지 반드시 적는다.

---

## [Unreleased]

- 강화학습 정책 가중치 보관 Release `weights-2026-11-14`: r45·r46·r47·r49 ONNX + 마지막 체크포인트·params, `rl/runs/export/` 전체 39개 (`rl/README.md` 결과 행) (2026-11-14)
- 고침: `docker/Dockerfile.so`(arm64 .so 서버 이미지)가 `.gitignore`의 `*.so`에 걸려 저장소에 없던 것 — 예외 추가. 맨 위 발표 양식 pptx는 git 제외 (2026-11-14)
- 강화학습 5단계 태스크 `Rospider-Course-v0`: 평지·험지·계단을 잇는 십자 코스(`course_terrain`), 가닥을 따라가다 끝에서 멈추는 명령(`course_command.py`), 앞이 평지일 때만 깎는 몸 흔들림·발 미끄러짐 벌점, 구간별 채점 `rl/scripts/eval_course.py` (실험-0028)
- 고침: 발 들기·보행 위상 보상이 접촉 센서 번호를 로봇 몸 번호로 써 발끝 대신 base_link·coxa를 읽던 것 (10-24부터). `mdp._feet_in_asset`
- 고침: `eval_step`·`eval_terrain`이 `play_mode`의 무작위 지형 위에서 행·열 이름표를 붙이던 것 — `curriculum=True`로 재도록. 이전 표의 높이별·지형별 값은 이름표와 안 맞는다 (실험-0028)
- 강화학습 4단계 태스크 `Rospider-Stairs19Track-v0`: 십자 직선 계단 트랙(양옆 뚫림, 평지→계단→평지→계단)·참 있는 피라미드 지형(`terrain_mixed.py`), 지형 기준 발 들기 보상(평지 5 cm, 양쪽 오차)·평지 높이 들기 벌점·왼오른 접지 대칭 벌점(`mdp.foot_clearance_terrain/foot_overlift/gait_symmetry`) — 평지 계단 걸음·한쪽 주축·집 계단 옆으로 흐름 고치기 (2026-10-27)
- 튐 진단 `rl/scripts/jump_check.py`(매 스텝 위 속도·발 접촉력·몸통 접촉·행동 점프) — 정지 출발 리셋 자리 겹침을 찾아 `mdp.reset_root_state_edge_mix` edge_x 0.23 → 0.08, 채점 start_ahead 0.65 추가(r47). 계단 집 지도 Gazebo 멈춰서 찍기 82.8 %·Isaac 84.2 %(`maps/stairs_house*`) (2026-10-27)
- 계단 있는 2층 집 월드 `rospider_gazebo/worlds/rospider_stairs_house.sdf`(`tools/make_house.py`가 SDF·USD·JSON을 같은 기하로 냄 — 공개 집 월드에는 계단이 없음), 지도 따기 길 `routes/stairs_house.yaml`, Isaac 끝에서 끝 영상 `rl/scripts/record_house.py`(집 USD를 `terrain_type='usd'`로, 웨이포인트 헤딩 명령) (2026-10-26)
- 강화학습 3단계: 단마다 높이가 다른 계단 지형 `rl/rospider_rl/terrain_mixed.py`(참 포함, 오르막·내리막, 너비 0.25·0.30)와 태스크 `Rospider-Stairs19Real-v0`(상한 19 cm = 0.8 L, 발 들기 19 cm). r45(Stairs16Real)가 15 cm 단 열 개 연속·한 단 100 %로 2차 목표 통과(실험-0028) (2026-10-26)
- 강화학습 로봇 USD에 링크 메시 충돌 껍질 추가(`ws/src/rospider_isaac/tools/fix_colliders.py`, `train.sh usd` 단계) — Isaac Sim 6.1 임포터가 메시 충돌을 버려 다리·몸통이 발끝 구만으로 닿았음(다리끼리·단 옆면 통과의 원인) (2026-10-25)
- 강화학습 다리 구동기를 PhysX 암시적 드라이브로(ADR-0018, `robot.LEG_ACTUATOR_IMPLICIT`, 태스크 `Rospider-Step-Implicit-v0`) — 명시적 지연 PD는 사전 보행만으로 3 s 안에 77~96 % 넘어지는 수치 떨림(떨림·Gazebo 표류의 공통 원인) (2026-10-25)
- 강화학습 로봇 자기 충돌 켬(`rl/rospider_rl/robot.py enabled_self_collisions=True`) — 꺼져 있어 다리끼리 뚫고 지나가는 걸음이 학습됐음(실물 불가). 이후 판부터 적용 (2026-10-25)
- 단 인식(ADR-0017, 실험-0029): `rospider_perception/stair_finder.py`(깊이 영상 → 몸 앞 높이 지도 → 첫 단의 거리·높이·모서리 각)와 `stair_finder_node`(`/stair/edge` 5 Hz, `--once`). 합성·Gazebo(6 cm 상자)에서 높이 1 cm·거리 3 cm 안. 접근 스킬은 다음 (2026-10-25)
- 강화학습 2차 목표(ADR-0016): 태스크 `Rospider-Stairs10-v0`(단 10.7 cm, 몸 높이 자유, 잔차 0.5)·`Rospider-Stairs10V-v0`·`Rospider-Stairs16-v0`(앞 높이 지도 117점을 actor에, `scan_params.py`; 16.6 cm 상한), 체크포인트 따뜻한 출발 변환 `scripts/widen_checkpoint.py`(행동 폭 배율·관측 열 끼우기), `Rospider-Step-Edge/Clean-v0`, 단 앞 시험 벽 비빔 지표 (2026-10-25)
- 강화학습 단 오르기 영상 `rl/scripts/record_step.py`(장면 카메라 센서로 기록, 로봇 따라가는 카메라; 헤드리스 검은 화면은 Kit 캐시 폴더 쓰기 권한이 원인). 전진 보상·교육과정을 목표 헤딩 기준으로, `eval_terrain/eval_step --heading`, 네 단 열 — r21이 5~6.6 cm 단을 도움닫기로 네 단 연속 87~100 %(실험-0028) (2026-10-24)
- 강화학습 1차 목표를 5~6 cm 단으로(ADR-0015): 단 상한 7.1 cm 교육과정 태스크 `Rospider-Step-v0`, 예전 행동 폭(r9~r16)으로 이어 학습·채점하는 `Rospider-Step-Narrow-v0`(`ResidualGaitActionCfg.lift_femur/lift_tibia`, 내보낸 meta가 태스크 값을 적음), `eval_step.py`가 태스크 지형의 단 높이 범위를 따름, 이어 학습은 `train --checkpoint`. 보상 재설계 판 r12~r18(실험-0028): 보상 합 0 자르기 환경 `RospiderRLEnv`, 스윙 발만 들기 보상, 끝남 벌점 −100, 끝남 높이를 스캔 최저점 기준으로, 단 앞 시험 받침 2.0 m 고정 (2026-10-24)
- 강화학습 보행 시작(ADR-0014, 실험-0028): `rl/`(Isaac Lab 3.0 + rsl_rl PPO, ROS 아님) — 18자유도 팔 고정 URDF를 base_link 루트로 묶어 지연 PD 서보로, 공식 삼각보행 사전 + 관절 잔차 행동, 실물이 재는 관측만 actor에(비대칭 critic), 다리 길이 비율 지형 교육과정, 태스크 `Rospider-{Flat,Rough,Stairs}-v0`. 도커 `isaac-rl` 프로필(`Dockerfile.isaac-rl`). 문헌·저장소 조사 2건(`docs/3-사실과출처/리서치-RL보행문헌·저장소`). 첫 결과: 평지 정책 0.2 m/s 명령에 82 %·넘어짐 1 %(사전만 97 % 넘어짐), 험지 정책 전 지형 30~70 %; 평지 정책은 ONNX → `rospider_policy` 노드로 Gazebo 공식 스택에서도 선 채 걸음(sim2sim), 험지 정책은 아직 전이 안 됨 (2026-10-24)
- 집게 쥠 확인을 카메라로(`block_finder --held`, 집게 사이 창의 나무색 비율 — 시뮬 서보 위치 읽기는 명령값만 돌려줘 못 씀): `official_pick`이 집은 직후·탑 앞에서 확인하고 빈손이면 다시 집는다, 운반 자세(0.15 m·0.10 m), 든 채 볼 때 손목을 쥔 각도에서 90° 돌림, 탑 네모를 0.30 m에서 한 번 더 봄(앞거리만), 놓은 뒤 0.15 m 물러남. `block_finder --pose odom`이 서 있는 높이를 발끝 TF로 잡음(`is_feet_floor` — URDF base_footprint는 실제 선 자세보다 3.9 cm 아래라 0.45 m 네모가 2~4 cm 멀게 보였음), `BLOCK_FINDER_SAVE`로 찍은 영상 저장(진단). 다리 오도메트리 앞걷기 배율 0.913을 도구에서 보정. `official_pick`의 선 높이(`BASE_Z` 0.116)도 발끝 TF로 잰 0.0774로 — 손끝 명령이 3.9 cm 낮게 가 2층부터 아래 블록을 밀던 것. 참값 없이(/odom + 카메라 + 쥠 확인) 3층 기둥 완성 6~18 mm(실험-0027 ⑩ 22판). 팔 관절 한계를 공식 URDF 값(±120°)으로 되돌림 — IK 범위로 좁힌 것이 예전 스택 관찰 자세(joint4 −119°)를 걸어 회귀 2/9 (ADR-0013 수정, 실험-0027 ⑩·⑪) (2026-10-24)
- Isaac 길찾기 5곳 판 `isaac_nav_r1`(4/5 도착, 10 cm 안 2/5) — Gazebo 공식 스택과 동시 운용(두 번째 공식 컨테이너, 도메인 18). 공식 EKF(rf2o)가 제자리 회전에서 발산(odom 90 m 점프) → 참값 없는 집기는 덧씌우기 다리 오도메트리로 (2026-10-24)
- 팔 기하를 공식 IK 값으로(ADR-0013): `hardware.apply`가 손끝을 joint4 축에서 0.167 m로, 팔 한계를 공식 범위로. 공식 IK 틀 원점 추정(+0.067, +0.004, −0.066). `arm_check.py`가 생성 URDF로 비교, 새 도구 `official_pick.py`(공식 IK·서보로 집기, `--find`는 block_finder로 찾아서). `--walk D`는 멀리서 찾아(`block_finder --far`) 공식 traveling 걸음 수로 걸어가 집기(걸음당 보폭×1.9·rotation×1.9 보정). `--stack N`은 블록 N개를 찾아 집어 탑 네모에 기둥으로 쌓기(3층, 참값 탑 2.6~10 mm·카메라 탑 7~22 mm; 접근은 앞 0.45 m에서 방향 맞춘 뒤 곧게). `block_finder --square`(빨간 네모 탑 자리), `--pose odom`. `official_pick --odom`(둘러보기, 참값 없이 집어 쌓기 — 네모 중심 4~5 cm), `--survey`. `block_finder`에 `--camera-frame`(공식 `depth_cam_link`)·`--far` — 실험-0027 (2026-10-24)
- 콘솔을 넷으로 나눔: console.py(ROS 노드)·console_web.py(HTTP)·console_ops.py(지도 세션·에이전트 subprocess)·console_map.py(지도 그림·시뮬 전용 채점). `/home/dev` 절대 경로를 파라미터 `tools_dir`·`maps_dir`·`world_sdf`(설치 공간 기본값)로. package.xml 빠진 의존 보충(openclaw·mission·virtual_hw), README 없던 폴더 6개에 README, 규칙.md 폴더 그림·노드 이름 예외, AGENTS.md 탐색 순서에 ws_official (2026-10-23)
- 공식 토픽 이름을 `rospider_virtual_hw/topics.py` 한 곳으로 (노드·도구·스킬 21개가 문자열 대신 읽음), `/cmd_vel` 중계를 `rospider_sim_overlay cmd_vel_relay` 하나로(배율 파라미터) — `tools/cmd_relay.py`·`compare/cmd_relay_slow.py` 제거. `compare/`의 스크립트 20개를 `rospider_virtual_hw/tools/compare/`로 옮김 (2026-10-23)
- 보행 중 팔 고정·앞 보기(ADR-0012): `servo_map.ARM_POSES` 한 곳, 콘솔 조종·claw_move_control·claw_navigation_manager가 걷기 시작 때 보냄(`walk_arm_pose`). `make_sim_urdf --arm-fixed`로 팔·집게 고정 18자유도 URDF(RL용) (2026-10-23)
- 콘솔을 한 화면으로: 가운데 카메라·시뮬 추정/참값/오차 표·작은 SLAM 지도·조종·지도 세션·임무·기억, 오른쪽 사이드바 OpenClaw 대화. 큰 지도(채점용·Vizanti)는 덮개. `/api/state`에 `truth_map`·`error`, `/api/posture`에 `forward`(공식 rtabmap 팔 자세, 카메라 수평) 추가 (2026-10-23)

### Added
- 콘솔 새 판(10-18, 사용자 지시 "좋은 UI 찾아 소스는 가져오고 사용자 경험은 REA로 베껴라"): ① 외부 [Vizanti](https://github.com/SeaosRobotics/vizanti)(BSD-3, ROS 2 가지)를 `ws_official/src/external/vizanti`로 가져와 rosbridge와 함께 띄우고 콘솔 지도·조종 탭에 iframe으로 — 지도·라이다·로봇·조이스틱·목표 찍기를 `presets/rospider.json`으로 미리 배치(`?layout=rospider`, 우리 손질 두 곳: 지연 매개변수 실수형, index.html 미리 배치 로더). ② OpenClaw Control UI는 frame-ancestors로 못 넣어, 그 사용자 경험(도구 활동 줄·막힌 이유 보이는 입력창·초안 보존·오류 띠·따라 내려가기 규칙·상태 칩)을 REA 정적 분석(`analyze-javascript-application`, 모듈 1,027개)과 공식 문서로 뽑아 우리 대화 탭에 옮김. 콘솔이 `openclaw agent --json`을 읽어 도구 호출 수·이름·모델·시간을 답마다 보여 준다. ③ `console_run.sh`가 Vizanti도 같이 띄움. 컨테이너에 `ros-humble-rosbridge-suite`·`web-video-server`·`python3-flask` 설치(Dockerfile.official 반영). REA는 `~/.claude/skills/reverse-engineer-anything` + MCP 등록(`~/.claude.json`)
- 시뮬 발끝 구 충돌(10-15, ADR-0011, 실험-0026): `make_sim_urdf`가 정강이 원본 메시의 끝 캡(반지름 9 mm, 공식 `end_*` 원점)에 구를 맞춰 충돌을 더한다(줄인 메시는 닫힌 채 그대로) — 2 % 간략화로 다섯 발이 8~10 mm 잘려 선 자세가 0.7° 숙여지던 것을 없앤다(롤 −0.07°, 피치 +0.01°). 비교용 `ROSPIDER_KEEP_RATIO`·`ROSPIDER_KEEP_ALL`. 측정 `rospider_virtual_hw/tools/contact_probe.py`
- Isaac 백엔드에 공식 뼈대(10-16, 사용자 지시): `isaac_bridge.py --official`(라이다·IMU를 /sim/scan·/sim/imu로), `isaac_world.launch.py`(sim_controller_manager + sim_* 제어기 topic_based, isaac_services_node), `robot.launch.py sensors:=isaac`(Aurora 대역만 생략 — `ld19_sim`은 /sim/scan→/scan_raw 변환기라 공통), `stack.sh isaac`, `compare.sh ROBOT_EXTRA=`, `isaac_sim.sh BRIDGE_ARGS=`. USD는 발끝 구·`end_RM` 사본 URDF로 다시 생성
- 멈춰서 찍기(10-16): `route_drive ROUTE_STOP_EVERY_S/ROUTE_STOP_WAIT_S`(걷다 공식 멈춤으로 쉬고 다시), `cartographer_stopscan.lua`(이동 필터 0.8 m — 멈춘 동안 스캔만 지도에)
- `explore_run.sh`에 `GAIT=ours`(10-16): 시뮬용 보행 모드로 자동 탐색. `compare.sh`·`explore_run.sh`는 이 모드면 보행 노드를 순간이동 전에 먼저 띄운다(궤적 제어기는 명령 없이는 다리를 안 잡아 로봇이 주저앉음). `overlay.launch slam_extra:=none` 허용
- 시뮬용 보행 모드(10-15 밤, 사용자 지시 "예전 보행에 99 % 장점을 가져와"): `sim_world.launch legs:=trajectory`(다리를 `leg_trajectory` 궤적 제어기로), `overlay.launch gait:=ours odom:=gait`(예전 `rospider_locomotion/gait_node` — 궤적 직접 재생·명령 0이면 쉼·`/odom_gait` + 예전 `ekf_legged.yaml`), `compare.sh slam overlay_ours`. 공식 뼈대의 센서·Cartographer·Nav2·OpenClaw는 그대로. 시뮬 전용 — 실물에는 공식 보행
- ROSpider 콘솔 `rospider_openclaw/console.py` + `web/index.html`(10-15, 사용자 제안): aiohttp 웹 화면 하나에 OpenClaw 대화(`openclaw agent --agent main`)와 카메라·지도(로봇·기억)·상태·임무 단계·멈춤. `tools/console_run.sh`, http://127.0.0.1:18800/
- `route_drive`에 `ROUTE_GAIT=traveling`·`ROUTE_STRIDE_MM`(10-15, 사용자 결정 "지도 그릴 때만 느리게"): 직진을 공식 traveling 보행(보폭 15 mm ≈ 30 mm/s)으로, 방향 수정은 제자리 cmd_vel 회전. 공식 cmd_vel 보행은 속도·주기를 줄여도 60 mm/s 아래로 안 내려간다(실험-0026). `compare.sh`에 `PERIOD=` 전달
- `terrain_scene.sh`에 줄 시간 `STAIRS_SECONDS`·`SLOPE_SECONDS`(10-15): 실시간 비율이 0.9로 오르자 50 s 경사 줄이 판 끝을 넘어 떨어졌다(실험-0026 험지 A/B)
- 공식 멈춤(`/controller/traveling` gait 0)을 `claw_move_control`(이동 끝)·임무 `go_to_place`(도착)·`walk_check`(정지)에 넣음(10-15, 실험-0026 멈춤 검증): 공식 보행은 `cmd_vel` 0만으로는 제자리걸음을 영영 이어 간다
- `semantic_mapper`에 높이 범위(`min_z_m`·`max_z_m`) — 바닥 아래·천장 위 점은 깊이 오류로 버린다(10-15, 대화 2판 9단계: 상자 z −0.39 m를 기억해 갈 수 없는 목표)
- 공식 URDF 사본 `rospider_sim_description/urdf/official_fixed/`(10-15, 이슈-0008): `end_RM` 발끝 원점 한 줄만 고침(다른 다리와 같은 메시 캡 중심). 시뮬 xacro와 `leg_odometry`가 사본을 읽는다. 공식 파일은 그대로
- `route_drive`(지도 비교 길 따라가기)가 걸리면 4 s 뒤로 물러나 다시 겨눈다(최대 2번, 10-15) — 발끝 구 SLAM 1·2판이 문기둥·벽에 걸린 채 다리가 걸어 오도메트리가 16 m 흘러 지도가 무너졌다(실험-0026)
- 다리 오도메트리 시뮬 배율 `leg_odometry_sim.yaml` scale 0.91 → 1.0(10-15): 발끝 구 뒤 참/오도메트리 0.999(실험-0026) — 잘린 메시 발의 9 % 미끄러짐이 없어졌다
- `stack.sh stop-overlay`가 launch가 끝나길 기다리고 Nav2 노드를 이름으로 지운다(10-15) — 2초 뒤 돌아오던 전 판에서 Nav2가 두 벌 떠 `bt_navigator`가 "unknown goal response"로 목표를 실패시켰다(실험-0026 대화 진행 판)
- OpenClaw 속도(10-15, 실험-0026): 스킬을 한 번 부르면 끝까지 기다리는 스크립트로(`claw-move-control/scripts/move.py`, `navigate.py --go --wait`, `mission.py --next`) — 도구 왕복이 응답 시간을 지배(한 왕복 4~6 s). 에이전트 생각 수준 low. 시간 기반 걷기 0.05 → 0.08 m/s(58 → 98 mm/s, 0.11은 포화). Nav2 속도 한계는 올려도 구간 시간이 안 줄어 기본값 유지 — `rospider_virtual_hw/tools/nav_speed.py`(돌고 있는 Nav2에 바로), `tools/speed_test.sh`, `tools/agent_timing.sh`
- 임무 패키지 `ws_official/src/rospider_mission/`(10-15): 시나리오 yaml → 단계 객체(`Step` 상속: sense·walk·goto·look·find·wait·report) → `mission_director` 노드(서비스 start/next/status/abort, 상태 토픽, 보고서). 자동 또는 OpenClaw 스킬 `rospider-mission`으로 대화 진행. `scenarios/house_tour.yaml`, `launch/mission.launch.py`, `tools/mission_run.sh`
- `rospider_virtual_hw/tools/foot_lift.py`: 공식 cmd_vel 보행의 발 들기·주기를 공식 API(`traveling` gait+10, `step_controller.py` 436행)로 바꾼다 — 기본 20 mm로는 30 mm 계단·15° 경사를 못 넘고 45 mm면 넘는다(실험-0026). `compare.sh`·`terrain_scene.sh`에 `FOOT=<mm>`
- 탐색·장면 도구(`rospider_openclaw/tools/`, 실험-0026): `explore_run.sh`(탐색 한 판 — 기동 순서·`/map` 퍼블리셔 검사·KEEP), `explore_probe.py`, `map_trinary` 노드(Cartographer 확률 지도 → explore_lite용 삼값), `scene5_run.sh`·`openclaw_scene.sh`(에이전트 한국어 지시 기록), `scene124_run.sh`(공식 11장 장면 녹화), `semantic_query_scene.sh`(기억 → 그 앞으로 → 사진 → 에이전트), `terrain_scene.sh`(험지 + IMU CSV + 녹화, `GAIT=traveling`), 밤샘 묶음 `night_chain*.sh`. 울타리 집 월드 `rospider_gazebo/worlds/rospider_tb3_house_fenced.sdf`(원본은 남쪽 가운데가 트여 프런티어가 안 닫힘). 공식 컨테이너에 Claude Code CLI(구독 로그인, OpenClaw claude-cli 백엔드)
- 의미 탐색: `rospider_openclaw semantic_mapper`(팔 카메라 RGB-D + VLM → 물건·방 이름을 지도 좌표로 기억, `~/find`·`~/list`·`~/look`, RViz 마커, `config/semantic_mapper.yaml`), `launch/explore.launch.py`(외부 `explore_lite`(m-explore-ros2, `ws_official/src/external/`, git 제외) + 의미 지도, `config/explore.yaml`), 덧씌우기 `nav:=legged_slam`(지도 없이 Nav2 길찾기만 — Cartographer와 탐색용), 스킬 `rospider-semantic-map`(`where.py`: 찾기·목록·보기·그 앞으로 가기). 실험-0026
- OpenClaw 에이전트 연결 `ws_official/src/rospider_openclaw/`: Hiwonder/OpenClaw(ROSOrin Pro)의 이동·장소 노드(`claw_move_control`·`claw_navigation_manager`, 토픽·서비스 이름 그대로, 속도는 `config/openclaw.yaml`)와 스킬 셋 이식 + 새 스킬 `rospider-sense`(라이다 구역 최단 거리·IMU 기울기), 에이전트 규칙 `workspace/AGENTS.md`, 띄우기 `tools/openclaw_run.sh`(설정·노드·게이트웨이·TUI). 장소 yaml `rospider_sim_overlay/config/places_tb3_house.yaml`(OpenClaw 형식, 한국어 별칭)을 공식 11.3.5 래퍼 `tools/vllm_navigation_sim.py`와 공유. OpenClaw 2026.10.3을 공식 컨테이너에 npm(Node 24)으로 설치 (이미지 반영은 미정)
- 공식 11장(대형 모델) 노드를 가상 로봇에서: 비공개 음성 SDK `speech`의 대역 `rospider_virtual_hw/speech/`(LLM·VLM·도구 호출은 `config/llm.yaml` 한 곳의 제공자 anthropic·openai 호환·mock, 키는 환경변수; 마이크·스피커 대신 글 `tools/say.py` → `~/rospider_voice/`), 띄우기 `tools/llm_run.sh`. 공식 이미지에 anthropic·openai·dashscope. 메모 18(중간 발표 1주 계획·시연 장면 8개), 리서치 둘(VLA·RL·시연 조사, OpenClaw·공식 11장 코드 분석)
- 팀 저장소를 GitHub 조직 `rospider`로 (https://github.com/rospider/rospider, 비공개): `physical_class`를 이력에서까지 뺀 사본을 올리고 `feature/sim-bringup` → `develop` → `main`을 통합(모두 같은 커밋), 작업 브랜치 삭제. 문서의 `git clone <this-repo>` 자리를 이 주소로
- 메모 17 `docs/4-메모/17-실물없이-제어테스트와-시연시나리오.md`: 실물 없이 조종·테스트 방법 선택(제조사가 공식 통합한 OpenClaw 스킬을 가상 로봇 위에 — `Hiwonder/OpenClaw` 저장소 확인; 강화학습·VLA는 보류, SpiderPi CPG+RL·NaVILA 근거)과 시연 시나리오 6개. 출처 표에 Hiwonder/OpenClaw 추가
- 팀 공유용 배포판 `tools/make_release.sh` → `dist/rospider-share/` (git 제외): ws_official 기준 스택(가상 하드웨어·imu_calib·덧씌우기)과 그것이 빌려 쓰는 예전 스택 패키지 다섯(interfaces·sim_client·sim_description·gazebo·navigation), docker 일체, 근거 문서, 배포판 README(`tools/release/README.md`: 구조·설치·센서·TF·RViz·이동·SLAM·Nav2·알려진 문제), 외부 소스 받기 `fetch_sources.sh`(공식 `490080f`·rf2o·AWS). 공유 범위는 센서·이동·SLAM·Nav2까지 — 팔·IK·집기·선 추종·비전·MoveIt·Isaac 제외. 발표 원고 `reports/2026-10-13-배포판/발표.md`. 공유 저장소(비공개) https://github.com/donghee-ai/rospider-share — `make_release.sh`는 그 폴더의 `.git`을 남기고 다시 쓴다
- 덧씌우기 SLAM 변형 `slam_extra:=cartographer_imu` (`rospider_sim_overlay/config/cartographer_imu.lua`): IMU를 Cartographer에 직접 넣어 중력 방향으로 스캔을 세우고 높이(z)로 바닥 빔을 자른다 — 공식 보행이 앞으로 약 1.2° 숙인 채 걸어 3.5~5 m 앞 바닥이 벽처럼 찍히는 것(실험-0025 참값 측정)의 대책. 기록 재생 도구 `tools/bag_slam.sh`·`odom_tf.py`(다른 도메인에서 같은 bag으로 설정만 바꿔 채점). 판마다 남기는 것을 늘림: `compare.sh`가 기록(bag: 레이저·IMU·오도메트리·참값·TF·Nav2 경로, `BAG=0`이면 끔)을 녹음하고 끝에 `tools/run_plot.py`로 그림 한 장(정답 벽 + 지도 + 참값·오도메트리 궤적 + 목표·오차 + 60초마다 로봇 자리·방향)을 만든다. `odom_log.py`가 CSV 머리에 절대 원점을 적는다. `compare.sh`에 `POSE=`(공식 내장 자세, 예: 조이스틱의 `SLAM_POSE` 100 mm)·`ARM=slam`(공식 지도 팔 자세)·`SLAM_EXTRA=` 환경변수. 공식 기본 자세는 수평으로 정의돼 있음을 확인 (`build_in_pose.py`) — ws_official/COMMANDS.md 6절
- 시뮬 화면 캡처 도구 (`rospider_virtual_hw/tools`): `capture.sh`(캡처용 Gazebo 창 — 3D 화면만, RViz 전체 화면, 한 장·녹화·30배속 빨리 감기), `gz_cam.py`(Gazebo 카메라를 로봇 기준 자리로·따라가기), `topic_rec.py`(영상 토픽 → mp4), `scenes.sh`(걷기·선 따라 걷기·색 쫓기·집·지도 그리기 공식/보완·길찾기 장면). 공식 앱 처리 영상(`~/image_result`)을 바깥 화면 옆에 붙인다. 공식 이미지에 ffmpeg
- 공식 스택 위 다리 오도메트리 `rospider_sim_overlay leg_odometry` (`odom:=leg`): 서보 펄스(`/controller_manager/servo_states`)를 공식 보행 부호로 펴 공식 URDF 발끝 → 디딤 발끝 2D 맞춤. 공식 `/joint_states`·TF는 RM coxa가 뒤집혀 쓰지 않는다. TB3 지도 11%·25% → 60%·46%, Nav2 0/5 → 5/5 도착(10 cm 안 2/5) (실험-0024). `nav:=legged`(표준 Nav2 + 예전 스택 nav2_legged + `/cmd_vel` 중계)
- 공식 이미지 `docker/Dockerfile.official`(`./run.sh official-build`): 공식 예제 의존 mediapipe 0.10.14·scipy·onnxruntime·xvfb·cartographer, numpy < 1.24 (공식 코드가 `np.float`). 공식 LiDAR 앱 셋·춤 셋·AprilTag·AR·MediaPipe 예제 둘 기동 확인 (`tools/features_test.sh`)
- 공식 뼈대 스택 `ws_official/` (실험-0024): 공식 패키지 25개를 고치지 않고 Gazebo에서 돌린다. 가상 하드웨어 `rospider_virtual_hw` — 공식 보드 노드 안의 SDK `Board`만 시뮬 보드로, LD19·Aurora930 드라이버 대역, aarch64 `.so` 셋은 ARM64 컨테이너(`official-so`)에서 실행하고 호출만 넘김(`sitecustomize` import 가로채기). `imu_calib apply_calib` 대역(원본 계산). 컨테이너 `docker/run.sh official`, 시뮬 URDF에 `controller_manager_name`·`robot_param_node` 인자(기본값은 그대로). 공식 보행·traveling 예제·LiDAR 회피 앱·팔 FK·self_balancing 동작 확인. 공식 위에 얹는 우리 설정은 `rospider_sim_overlay`(launch 인자: `odom:=cmd` 공식 odom_publisher+시뮬 보정값 EKF, `slam:=cartographer`) — 공식 파일은 그대로 겹쳐 읽는다
- SLAM에 Cartographer 2D 선택지: `sim.launch.py mode:=slam mapper:=cartographer` (`rospider_navigation cartographer.launch.py`, `config/cartographer_2d.lua`, 실시간 상관 매칭 끔). 같은 기록 둘에서 slam_toolbox 87.5%·77.4% → 97.3%·97.8%, 다시 걸어 딴 TB3 지도 정밀도 99.0%·재현율 76.6% — `maps/tb3_house`를 이 지도로 (예전 36%·50%). `route_drive --save`가 저장 전에 궤적을 끝낸다. 개발 이미지에 `ros-humble-cartographer-ros` (실험-0022)
- SLAM·AMCL 기록 재생 비교 (실험-0021): `map_check --align`(시작 자세 ICP로 다듬어 채점)·`--write`(월드 외곽선 → 정답 지도), 바닥 맞는 빔 지우기 `scan_level_node`(도구 — launch에선 뺌, 실험-0022). AMCL 이동 모델 Omni·센서 모델 조임(z_hit 0.95, σ 0.05, 빔 180) — 같은 기록에서 중앙 오차 182 → 20 cm
- 실기체 도착 점검 메모 `docs/4-메모/16-실기체도착점검.md`: 남은 미확인 표(누가·어떻게), 도착한 날 점검 순서·실측 표, Hiwonder 문의 초안(이미지·번역 허락·팔 사양). 프로젝트개요·교재분석이 가리키던 없는 '키트비교 7절 문의 문안'을 이 초안으로
- 수업 과제 `physical_class/` (Isaac Sim 6.1 RGB+Depth 센서 융합): ROSpider가 팔 카메라로 테이블 위 블록의 3D 위치를 구해 손가락 마찰만으로 집는다. 집기를 단계로 나누고 실패(닿음·빈손·손끝 막힘)를 로봇이 아는 것만으로 알아채 물러난다. RGB만 0/3·Depth만 1/3·융합 3/3 (자리 P1·P2·P3). `--video`로 화면 프레임 → GIF, 노션 원고 `notion/NOTION.md`. 6.1에서 로봇 다리·팔이 안 그려지던 것(인스턴스를 연 뒤에 풀어 렌더러가 원형을 잃음) — 인스턴스를 미리 모두 푼 사본을 연다. 저장소 의존 없이 돌게 `arm_ik.py` 등을 복사, 로봇 USD·원자료는 git 제외. 이전 주제(LiDAR+IMU 등)는 저장소 밖으로 옮김. 진행·막힌 곳은 그 폴더 README. 문서 검사에서 제외
- TB3 House SLAM 지도 `maps/tb3_house.{yaml,pgm}` (정밀도 36%·재현율 50% — 실험-0018). 온라인 맵 SLAM·Nav2 결과: 목표 미달. 걸을 때 몸 기울기 1~1.6°로 먼 빔이 바닥을 맞고, 참값 오도메트리로도 스캔 매칭이 지도를 틀어 놓는다
- Nav2 점검 `rospider_navigation nav_check` (회의 4-3): 길 파일의 목표(월드)를 지도 틀로 보내 도착 오차·시간을 참값으로, `--obstacle k`면 Nav2 경로 위에 상자(`obstacle_box`, TB3 월드 밖에 둠)를 놓아 회피를 본다. `routes/tb3_house_goals.yaml`. Nav2 최고 속도 0.05 → 0.04 m/s (≈ 50 mm/s, 실험-0016)
- Isaac 브리지 스폰 자리 `--spawn x y yaw` (`isaac_sim.sh` `SPAWN=`)
- 목표에서 객체 잡기 (회의 4-6): 인터페이스 `FindBlocks.srv`·`Pick.action`·`Place.action`, 서버 `rospider_perception block_finder_node`·`rospider_manipulation pick_server`, 작업 `rospider_task goal_pick`(Nav2 → 찾기 → 집기 → Nav2 → 놓기, 표준 인터페이스만). 띄워 둔 팔 노드를 `rospider_manipulation.arm_runner`로 옮겨 `scatter_task`와 함께 쓴다. 방 월드 3/5 — 통과는 상대 오차 1 mm, 월드 기준 오차 5~30 cm는 AMCL 위치 추정 오차 (실험-0020)
- 카메라 캘리브레이션 점검 `rospider_perception camera_calibration_check` (회의 4-7): 방 월드에 체커보드(8×6, 30 mm, 평소 3 m 위)를 두고 `/sim/set_model_pose`로 카메라 앞 30자세 → OpenCV `findChessboardCornersSB`·`calibrateCamera`. fx 426.0 대 camera_info 426.2 (0.07%), RMS 0.108 px. 실기체 `cameracalibrator` 절차 기록. `sim_client.set_pose`에 방향(쿼터니언) 인자 (실험-0019)
- `rospider_moveit_config` (회의 4-5): 공식 MoveIt 설정을 고침 — KDL(trac_ik 없음), 팔 제어기만(leg_controller 정의 없음, 그리퍼는 mimic 불일치), 가상 관절 `world_feame` 오타 제거, 시뮬 URDF. `moveit_check.py`: 무작위 관절 목표 10/10, 바닥 집기 3/3(작업 자세 — 기본 자세의 옆 집기는 카메라가 앞발에 닿아 거부) (실험-0019)
- 빠른 시작 `QUICKSTART.md`(설치 → 한 줄 기동 → 흩뿌린 젠가 → Isaac), 새 패키지 README 8개(인터페이스·파라미터·실행), `ws/src/README.md` 패키지 표를 새 구조로 (회의 2·3)
- SLAM 시험 월드 둘 (회의 7): `rospider_tb3_house.sdf`(TurtleBot3 House, Apache-2.0 — 메시 가구 4종은 상자로, `tools/import_tb3_house.py`), `rospider_aws_small_house.sdf`(AWS Small House, MIT-0 — 모델은 `tools/fetch_aws_small_house.sh`로 `ws/.gz_cache`에, 공개 지도는 `maps/aws_small_house_reference`). 출처 `worlds/README.md`. 스폰 자리 인자 `x`·`y`·`yaw`, 지도 따기 길 `route_drive`·`routes/tb3_house.yaml`, `map_check --world|--reference` 정밀도·재현율
- TF 점검 문서(`docs/2-우리가한것/TF점검.md`): 센서 틀 tf2_echo 값이 URDF 순기구학과 0.1 mm·0.01° 안, IMU −90°는 URDF 관절에만, `base_footprint`는 서 있을 때 바닥 5 cm 아래 (회의 4)
- 실행 환경 문서(`docs/3-사실과출처/실행환경.md`)와 URDF 수정 기록(`docs/2-우리가한것/URDF수정기록.md`) — 회의 결정 1·5. 개발 방향은 ADR-0007(시뮬 무관 구조 + Gazebo·Isaac 백엔드, MuJoCo 보류)
- ROS 2 패키지 셋: `rospider_manipulation`(`arm_pick_node`·`arm_ik`), `rospider_perception`(`block_finder`), `rospider_task`(`jenga_task`·`scatter_task`·`vision_pick`, `ros2 run`으로 실행). 시뮬 참값 읽기는 `rospider_sim.sim_truth` 하나로
- 확인한 사실: 공식 URDF의 IMU가 몸통에 yaw −90°로 달림, 카메라 링크 원점이 하우징 메시 안 (x +5.8 mm까지) — 파일을 열어 확인
- 흩뿌린 젠가 `tools/scatter_task.py`: 팔 카메라 둘러보기(`block_finder.coarse_blocks`) → 격자 A* → 다시 찾아 집기(`arm_pick_node stage:=pick`) → 탑으로 와 놓기(`stage:=place`). 로봇 자세 참값으로 9개 통과 (실험-0015). `--pose odom`(자체 추정 + 빨간 네모 `square_pose`)은 **아직 통과 못 함**
- 험지 시험장에 계단 오르내리기(한 단 30·40·50 mm × 3)·울퉁불퉁한 바닥(0~20·35·50 mm) 줄 (`tools/terrain_lanes.py`), `terrain_test.py --heading-gain`(방향 붙들기) — 붙들면 모든 줄 통과, 열린 루프는 내려오며 방향이 돌아 30 mm 계단 실패 (실험-0014)
- `tools/finger_boxes.py`: 바깥 손가락 충돌을 원본 메시에 맞춘 상자 16 + 원기둥 2로 (`config/finger_boxes.yaml`, 쥐는 면 0.23 mm 안). `make_sim_urdf.py --finger-mesh`로 원본 비교 — 접촉점 250 → 4~5, 실시간 계수 0.27 → 1.0 (실험-0013)
- `tools/servo_locate.py`: 공식 CAD 메시에서 서보 케이스를 찾아 링크별 서보 모델·위치를 낸다 (관절별 서보 확정의 근거)
- `tools/map_check.py`: 저장한 지도를 월드 참값(정적 상자)과 비교 — 유령 칸 비율, 거리 분포, 면 덮음
- 다리 오도메트리: gait_node가 보폭 × 미끄러짐 배율(앞 0.76, 옆 0.58)로 `/odom_gait`를 낸다. EKF 덮어쓰기 `ekf_legged.yaml`(기본)이 이것과 IMU·rf2o yaw rate만 쓴다 — 제자리 회전 가짜 이동 217 → 0 cm, 옆걸음 5 → 88% (`tools/odom_check.py`)
- slam_toolbox 덮어쓰기 `slam_legged.yaml`: 회전만 해도 스캔을 받는다 (Humble은 이동 거리로만 받았다)
- 험지 보행 설정 `config/gait_rough.yaml` (발 들기 45 mm, 주기 2.4 s) — 시뮬 단 40 mm·계단 30 mm×3·경사 25° (실험-0010)
- 팔 카메라 컬러 영상으로 블록 찾기(`tools/block_finder.py`)와 위치를 주지 않고 집기(`tools/vision_pick.py`) — 실험-0009
- 실험-0008 (바닥 젠가 3층), 이슈-0003 (손가락 접촉이 시뮬을 30배 느리게), 막힌 곳 78~89 (ko·en)
- 험지 시험장 `worlds/rospider_terrain.sdf`(단 20~60 mm, 계단 30 mm×3, 경사 10~25°)과 판정 도구 `tools/terrain_test.py`.
  만들기만 했고 **아직 안 돌렸다**
- 바닥 젠가 3층 작업 (`tools/jenga_task.py`): 작업 자세(앞다리 벌리기) → 몸 앞 초승달에 탑(45° 회전)·공급 더미 두 곳 →
  층의 첫 블록은 제자리, 나머지는 20 mm 떼어 놓고 그리퍼로 밀어 붙인다. 블록 9개, `build --moves`로 이어 하기
- arm_pick: 쥠 판정(손가락이 블록에 막혔을 때만 파지 보조), 밀어 붙이기(두 손가락 면), 시뮬 시계로 기다리기
- 그리퍼 표면 계산 도구 (`tools/gripper_geometry.py`) — 명령값별 손가락 안쪽 간격·바깥 폭·손끝 깊이
- gait_node 자세 바꾸기: 서 있을 때 `stance_feet_mm`·`crouch_mm`을 바꾸면 다리를 하나씩 들어 옮긴다
  (`stance_step_seconds`). 젠가 작업 자세(앞다리를 옆·뒤로)에 쓴다
- 문서 세트 초안: 개요, 하드웨어, 시나리오, 구조, 시뮬레이션, 로드맵, 참고자료
- 개발 컨테이너 (ROS2 Humble + Gazebo Fortress + MoveIt2 + MuJoCo)
- 한국어·영문 재현 가이드
- 팀원 온보딩 문서, 협업 규칙, PR·이슈 템플릿, CI 위생 검사
- 저장소 규칙 (폴더 구조, 원장, 이슈 기록, ROS 패키지 명명)
- 키트 등급 비교 (docs/3-사실과출처/10) — 변형 24개 가격, 포장 목록 이미지 기반 구성 차이
- 컨트롤러 비교 (docs/3-사실과출처/11) — 5종 사양·가격, 보유 Orin Nano Dev Kit 활용안과 리스크
- 한국어화·강의 계획 (docs/3-사실과출처/12) — 공식 위키 11장 73절 목차, 난이도·영상 우선순위, 워크플로
- ADR-0004 방향 전환 기록
- M0 미팅 요약 (docs/3-사실과출처/13) — 오늘 정할 세 가지(등급·컨트롤러·대수), 권고안 A/B 비용, 물어볼 것 6개.
  전문 용어 없이 쓴 한 장짜리
- 시뮬레이션 가이드 (docs/2-우리가한것/실행방법/ko·en/SIMULATION.md) — 컨테이너 빌드부터 RViz까지, 막힌 곳 7건 기록
- `ws/src/rospider_sim` 패키지 — MuJoCo 변환(`make_mjcf.py`), 점검(`mj_check.py`), 뷰어(`mj_view.py`), 조절값 yaml
- MuJoCo에서 6족이 서는 것 확인 — 몸통 높이 0.064 m, 잔여 속도 0. 서 있는 자세(femur -0.9, tibia 0.7)는
  공식 기본 자세가 발끝 좌표로만 공개돼 있어 직접 찾은 값
- ADR-0005 개발 컨테이너를 ROS 2 Jazzy로
- Gazebo Harmonic 브링업 — 래퍼 xacro(ros2_control 24축, 센서 3종), 자체 월드, launch, 브리지.
  컨트롤러 4개 active, 센서 정상 수신(IMU 80 Hz, LiDAR 8 Hz, 카메라 12 Hz), 실시간 계수 0.88
- 시뮬 점검·정리 도구 (`gz_check.py`, `stop_sim.sh`)와 화면 캡처 4장 (docs/2-우리가한것/실행방법/images/)
- 시뮬 보행 — 공식 `kinematics.so`(aarch64)를 ARM64 컨테이너에서 TCP로 빌려 쓰는 `ik_server.py`와
  삼각보행 `gait_node`. 평지 직진 18.6 mm/s, 보폭 상한으로 큰 명령에서도 멈추지 않음.
  공식 IK와 URDF 치수가 25mm 어긋나는 것을 `calibrate_signs.py`로 확인
- Isaac Sim 6.1 브링업 — `Dockerfile.isaac`(우리 Jazzy 이미지 + Isaac 6.1), URDF→USD 변환기,
  물리 점검기. 관절 29개로 MuJoCo·Gazebo와 일치, 2초 뒤 몸통 높이 0.179 m
- WASD 키보드 조종 (`teleop_wasd`) — 공식 위키의 `teleop_twist_keyboard`(i/j/k/l) 대신 수업용 키 배치
- Isaac Sim에서 WASD 보행 — `isaac_teleop.py`가 `gz_ros2_control` 자리를 대신해 관절 명령을
  articulation에 넣는다. 보행 노드·공식 IK는 Gazebo 때 것을 그대로 쓴다. 전진 약 180 mm/s,
  실시간 계수 0.6, 정지 명령에서 즉시 멈춤. `isaac_sim.sh`로 컨테이너 3개를 한 번에 띄운다
- MuJoCo에서 WASD 보행 — `mj_teleop.py`. 실시간 계수 1.00, 전진 175 mm/s로 Isaac(180 mm/s)과 일치.
  세 시뮬레이터가 같은 URDF·같은 보행 노드·같은 공식 IK로 돈다
- 상태 추정 — 공식과 같은 구성(rf2o 라이다 오도메트리 + robot_localization EKF + madgwick IMU 필터)을
  시뮬에 이식. 25초 직진에서 EKF 오차 1.5% (실제 1.330 m, 추정 1.350 m).
  `/odom`과 TF(odom→base_footprint) 발행. `imu_calib`만 뺐다 — 시뮬에는 보정할 편향이 없다
- SLAM — 공식과 같은 slam_toolbox 구성. 창고 월드에서 24.6×24.4 m 지도 생성(5cm 격자, 점유 4,731칸).
  Jazzy의 slam_toolbox는 lifecycle 노드라 공식(Humble) 런치 방식으로는 조용히 멈춘다
- RViz 설정 (`rviz/sim.rviz`) — 로봇·TF·라이다·오도메트리 궤적·지도·카메라
- 센서를 실기체 사양으로 맞춤 — LD19 450빔(0.8°)·10 Hz, IMU 50 Hz, 전처리도 실기체와 같은 체인
  (`/scan_raw` → laser_filters 0.2~15 m + 각도 크롭 → `/scan`, `imu_corrected` → madgwick → `/imu`).
  센서 프레임은 `<gz_frame_id>`로 URDF 링크 이름에 맞췄다.
  라이다 최소 거리만 0.02 대신 0.05 m다 — 시뮬에서는 라이다가 자기 하우징을 보기 때문이다.
  이 체인을 붙인 뒤 상태 추정 오차가 29% → **1.5%**로 좋아졌다
- 원격 화면 보기 가이드 (docs/2-우리가한것/실행방법/ko·en/REMOTE.md) — noVNC로 브라우저에서 시뮬 화면 확인
- Isaac Sim 5.1 이식 — 5.x 임포터 API 지원, Isaac 내장 3.11용 rclpy로 ROS 연결, 방 월드·IMU·라이다
  450빔·`/clock`·`/joint_states` 발행. 0.94 m 직진, 같은 상태 추정 런치로 EKF 오차 −3.7%
- `isaac_sim.sh usd` — URDF → USD 한 줄
- Isaac 로그에 참값 x·y·yaw

### Fixed
- 컨테이너의 DDS·Gazebo 멀티캐스트가 LAN으로 나가 서버 인터넷이 가끔 끊기던 것 (`network_mode: host`): 컨테이너는 손대지 않고 호스트 NIC 이그레스(tc)에서 239.255.0.0/16만 떨어뜨린다 — `docker/host-dds-lan-block.sh`·`.service`. 처음엔 compose에 `ROS_LOCALHOST_ONLY=1`·CycloneDDS 루프백 xml을 넣었다가 되돌림 (컨테이너 설정을 바꾸지 않기로)
- 공식 스택 시뮬의 시작 자이로 편향이 ≈0으로 잡히던 것 (`rospider_virtual_hw sim_board`): 기동 직후 시뮬이 거의 멈춰(r ≈ 0.04) 자이로가 r배로 줄어 편향까지 0처럼 보였고, 공식 보정이 그걸 잡아 판 중 방향이 분당 3~4° 흘렀다 — r이 0.95를 넘을 때까지 IMU를 내지 않는다 (실험-0025 기동 탐침)
- `imu_calib apply_calib` 대역의 시작 자이로 편향: 처음 100개를 그냥 평균해, 시뮬에서 순간이동·착지로 흔들리는 동안 찍히면 편향이 ≈0으로 잡혀 EKF 방향이 분당 2~4° 흘렀다 (실험-0025 길찾기 덧씌우기 2·3판, 기록 재생 비교 무효). 큰 요동(0.3 rad/s·3 m/s² 넘는 샘플)만 버리고 500개(10 s)를 평균한다 — "연속으로 가만히" 조건은 서 있을 때의 서보 떨림 때문에 영원히 못 채워 IMU가 안 나왔다
- 공식 컨테이너의 AWS Small House 월드 (`rospider_virtual_hw sim_world.launch.py`): 예전 스택 launch처럼 `ws/.gz_cache`의 모델 폴더를 `IGN_GAZEBO_RESOURCE_PATH`에 더한다 — 없으면 `model://`을 못 찾아 Gazebo가 꺼지고 묶음이 멈췄다 (실험-0025). `tools/compare.sh`가 판 끝에 공식 Nav2 묶음 노드(`component_container_isolated`)도 끈다 — 안 끄면 다음 판 Nav2와 겹쳐 바로 실패
- 공식 스택 시뮬의 자이로 시간 기준 (`rospider_virtual_hw sim_board`): 공식 노드는 실물처럼 벽시계, Gazebo는 시뮬 시간이라 시뮬이 느려지면(실시간 비율 r) EKF 회전이 1/r배로 커졌다 — r 0.9·0.75에서 회전 +11%·+34% (`tools/timebase_test.sh`). 자이로를 최근 0.5 s의 시뮬/벽시계 시간 비로 곱해 벽시계 1초당 값으로 낸다 → 세 경우 모두 0.5% 안. 그 전에 잰 공식 스택 지도·길찾기(실험-0024)는 이 오차가 섞여 있다 (실험-0025)
- Isaac 카메라 영상이 하얗게 날아가 나무색 블록을 못 찾던 것: 브리지 조명을 `isaac.yaml` `lighting`(하늘빛 800 → 300, 해 2500 → 900)·`ground_color`(0.75, Gazebo 바닥과 같게)로 빼고, 블록 색 문턱 (R−B)/R 0.18 → 0.10, (G−B)/R 0.10 → 0.06 (렌더러마다 채도가 다르다 — 실기체 카메라로 다시 잰다). Isaac 흩뿌린 젠가 둘러보기 4 → 9개, 첫 블록 집기 성공 (실험-0023)
- Nav2가 막다른 곳에서 돌아서지 못해 포기하던 것: 제자리 회전 명령이 측정 회전 속도 + 가속 × 주기로 늘어 다리 로봇에선 0.03 rad/s에 묶였다 — `nav2_legged.yaml` `max_angular_accel` 0.3 → 3.0 (가속은 velocity_smoother가 제한). 남동 방 끝 → 시작점 포기 → 278 s 도착 (실험-0023)
- 파지 보조 떼기가 가끔 안 먹어 놓은 블록이 손에 붙은 채 따라오던 것 (막힌 곳 123 재발, 참값 없는 젠가가 2번째에서 멈춤): DetachableJoint 상태(`output_topic` `/rospider/<model>/state`)를 브리지로 받아 `sim_services_node`가 상태가 바뀌었는지 보고 3번까지 다시 보낸다. 고친 뒤 참값 없는 판은 9개를 다 놓음 (재시도는 안 일어남)
- SLAM 지도가 제자리 회전·복도에서 돌고 밀리던 것 (참값 오도메트리로도): slam_toolbox 매칭 벌점이 공식 σ·하한에선 사실상 꺼져 있었다 — `slam_legged.yaml` 거리 σ 0.1·방향 σ 0.04, 하한 0.1·0.05, SLAM 입력 `/scan_level` → `/scan`. 같은 기록 재생 9~19% → 76~88%, 다시 걸은 TB3 지도 19 → 61%·70% (실험-0022, 이슈-0006)
- 흩뿌린 젠가: 공식 걸음이 멈춤 명령 뒤 23 mm 더 걷는 동안 팔이 자세를 읽어 블록이 15 mm 어긋나 놓이고 밀기가 탑을 밀던 것 — `Walker.go()`가 몸이 설 때까지 기다리고 좁은 목표는 다시 맞춘다 (길 중간 점은 이어 걷는다). 참값 판 허용 안 3/9 → 9/9 (실험-0015)
- 공식 저장소를 실물로 열어 보고 고친 경로 (커밋 `490080f`): URDF 입구 `rospider.urdf.xacro` → `rospider.xacro`, 팔 6축 → 5축 + 그리퍼, MoveIt 설정은 새로 만들지 않고 공식 `robot_moveit_config`를 고친 `rospider_moveit_config`를 쓴다 (SETUP ko·en). 패키지 25개 이름·경로 표를 `출처-repositories`에, AGENTS·CLAUDE 미확인 목록에서 URDF 유무·패키지 이름·경로를 뺌
- Isaac 컨테이너(root)가 `rospider_isaac/tools/__pycache__`를 남겨 다음 `colcon build --symlink-install`이 `can't copy ... __pycache__`로 실패하던 것 — `isaac_sim.sh`에 `PYTHONDONTWRITEBYTECODE=1`. Isaac 로그의 실시간 계수를 스텝 수 × dt 대신 시뮬 시계로 (그리는 스텝은 물리가 더 간다), `isaac_check.py`의 물리 variant 대소문자
- 흩뿌린 젠가(참값 없음)에서 블록 하나 다녀오는 사이 `/odom`이 23~85 cm 흐르던 것: 멈출 때 `gait_node`가 공식 궤적의 쉬는 위상(1/4·3/4 주기)까지 마저 걷는다 — 아무 위상에서 멈추면 디딘 발이 최대 13.5 mm 끌려 몸이 밀렸다. 다리 오도메트리 배율을 열린 루프·작업 속도 0.027 m/s에서 다시 잼: 기본 0.63·0.53 → 0.83·0.65, 작업 자세 0.65·0.47 → 0.78·0.60 (벽 옆에서 잰 값은 틀렸다, 실험-0016)
- TB3 House 지도 따기 길: 시작을 북쪽 복도(−1.0, 0.45)로 — 가운데 문(우편함 옆 0.5 m)에서 다리가 기둥을 밀며 몇 분 걸렸고, 그동안 다리 오도메트리가 걸음을 세어 `/odom`이 18 m 흘렀다. `route_drive` 막힘 판정 120 → 30 s. AWS 모델 둘(Dumbbell·ShoeRack)의 관성 대각 0을 받을 때 고친다 (Fortress가 월드를 거부)
- 놓았다던 블록이 손에 붙은 채 다음 블록을 찾다 카메라를 가리던 것 — 브리지 발행기와 파지 보조 플러그인 사이 연결이 한 토픽(jenga_7 detach)에서만 끊겼다. 붙이기·떼기를 GZ로도 직접 한 번 더 보낸다 (막힌 곳 123)
- 팔 카메라가 월드 대각선(요 45°±9°)을 볼 때마다 빈 영상을 내던 것 — 센서가 하우징 안에서 앞판을 통해 봤다. 앞판 바깥 `depth_cam_lens` 링크로 옮김 (막힌 곳 122)
- 자이로 편향을 축마다 잡는다 (`imu_lowpass_node`) — 선 채로 x축만 흔들리는 시뮬에서 "모든 축 조용" 조건을 못 채워 z 편향이 안 빠졌고 yaw가 27분에 −144° 흘렀다 (막힌 곳 121)
- 흩뿌린 젠가(참값 없음): 다가가다 놓친 블록은 마지막으로 본 자리로, 헛걸음 기억이 가린 후보는 둘러봐 없을 때 되살린다, 탑 앞 네모는 ±25° 안에서만 (90° 대칭 오인으로 블록을 260 mm 옆에 놓았다), 첫눈에 없으면 좌우 35° 돌아본다 (막힌 곳 116~120, 실험-0015)
- 끝 쥐기에서 손목 ±90° 접기가 뒤집혀 반대 끝을 쥐던 것 (`end_grip`), 로봇 그림자가 블록 반에 걸리면 못 찾던 것 (`block_finder`) — 실험-0015
- 공식 URDF 발끝 링크 `end_*`가 정강이 충돌 메시를 겹쳐 담던 것을 `make_sim_urdf.py`에서 제거 — 쥐는 순간 몸통이 8.5~16 mm 꺼지던 원인 (실험-0013)
- 밀린 젠가 블록이 긴 축으로 11 mm 미끄러지던 것 — Gazebo 마찰 피라미드 축이 월드 x·y라 45° 탑에서 월드 x로만 미끄러졌다. 블록 마찰 방향(fdir1)을 긴 축에
- 밀기 동안 그리퍼 yaw가 어깨 회전(6.7°)을 따라 돌아 밀린 블록이 7.7° 돌던 것 — 손목을 걸음마다 되돌린다
- Gazebo IMU 앨리어싱: 50 Hz 순간값이 50 Hz 보행과 위상이 묶여 회전을 141%로 쟀다 → gz IMU 250 Hz + `imu_lowpass_node`가 5개 평균해 50 Hz (99%)
- Gazebo 카메라가 빈 장면(배경색 한 색, 깊이 0%)만 내던 문제 — 센서 렌더러 ogre → ogre2. `gz_check.py`가 한 색 영상을 잡는다
- 험지 판정: 장애물 위 구간의 최고 높이로, 끝에서 떨어진 뒤 기울기 제외
- Gazebo 파지: 작은 충돌 메시(삼각형 6000개 이하 — 손가락·손목 등 9개)는 줄이지 않는다.
  줄인 손가락 메시는 닫힌 면에 구멍이 나(모서리 닫힘 83~89%) 블록 안으로 5 mm씩 파고들었다
- Gazebo: 로봇 **전 링크에 충돌** — 원본 메시에서 삼각형만 줄인다 (104만 → 7.2만, fast-simplification).
  예전엔 발끝 구·손가락만 남겨 로봇이 작업대 안에 파묻혀도 몰랐다 (이슈-0002). 상자 근사는 모양이 달라 버렸다
- 방 월드 작업대를 꽉 찬 상자 → 상판(윗면 0.245 m) + 다리 4개. 로봇은 작업대 앞 바닥에 선다
- arm_pick: 모든 단계에서 손끝각을 놓는 각에 맞춘다. `base_height` 0.060 (발끝 메시로 설 때)
- 공식 위키 URL 2개 복원 (예전 폴더 개편 때 URL 안의 `docs/`까지 바뀌었다)
- Gazebo 파지: 손가락 사이에 붙어 있던 지름 24 mm 구 제거 (`end_effector_link`가 발끝 규칙에 걸렸다)
- Gazebo 파지: 손가락 충돌을 원본 메시 → 주축 방향 상자 (잡는 동안 실시간 계수 0.02 → 0.77)
- arm_pick: 손가락 끝 쪽으로 잡는다 (`grasp_height`). 내려놓을 때 손가락 끝이 받침 블록을 쳐서 밀었다.
  3층 쌓기 xy 6 mm 안·높이 정확 (전에는 층마다 15 mm 쏠림 — 버그가 상쇄돼 높이만 맞았다)
- MuJoCo: `/joint_states`가 비어 나가던 것 — 관절 종류를 numpy int와 열거형으로 비교해 늘 거짓이었다
- Isaac: 직진 명령에 돌던 것 — 발·손가락 말고 충돌을 끈다 (Gazebo·MuJoCo와 같은 구성)
- Isaac: 임포터가 무시한 관절 게인을 실행 때 덮어쓴다 (MuJoCo와 같은 값, °당 단위 변환)
- Isaac: 다리 토크 상한을 URDF 1 N·m 대신 실기체 HX-35HM 3.43 N·m로
- Isaac: 그리퍼 — 임포터가 깨뜨린 mimic을 떼고 손가락 6개를 각자 위치 제어 (Gazebo와 같다). 팔·그리퍼 토픽도 받는다
- Isaac: 궤적을 `time_from_start` 동안 보간한다. 마지막 점으로 바로 뛰어 팔을 접을 때 로봇이 밀리거나 뒤집혔다
- Gazebo: 스폰 직후 DetachableJoint를 전부 푼다. 붙은 채 시작해 블록 셋이 손목에 용접된 채 끌려가고
  로봇이 5.6 mm 들려 있었다 (방 월드에서 한 걷기·SLAM·Nav2 결과는 이 상태였다 — 재측정 필요)
- arm_pick: 손목(joint5)으로 그리퍼 yaw를 블록에 맞춘다 (`target_yaw`·`place_yaw`). 놓인 블록이 ±50° 돌던 것 → ±4°
- arm_pick: 어깨 높이에 몸통 높이(`base_height` 0.065 m)를 더한다. 빠져서 손이 블록 6.5 cm 위에서 닫혔다 (검증 중)
- MuJoCo 센서 — IMU(50 Hz), 라이다 450빔(10 Hz, `mj_multiRay`), Gazebo와 같은 토픽 이름.
  `make_mjcf.py --world`로 Gazebo 방 월드를 그대로 읽어 넣는다. 같은 상태 추정 런치로 EKF 오차 +5.1%
- 자율주행 — SLAM 지도(`maps/room`) + Nav2(공식 설정, DWB). 1.13 m를 가서 목표 10 cm 안 도착,
  AMCL 오차 6 cm. 단 361초로 느리다. `launch/navigation.launch.py`, `config/nav2.yaml`
- 보행 노드 회전을 발끝 반경 기반으로 고침 — 전엔 명령의 5%(부호 반대)였고 이제 121%.
  전진은 0.04 m/s까지 110%로 추종 (실측)
- 팔 역기구학 `arm_ik.py` — URDF 치수로 직접 푼 해석해. 시뮬 TF 실측 오차 **4.5 mm**.
  공식 `inverse_kinematics.so`는 URDF와 영점 자세가 달라(부호 조합 전수 시험에도 134 mm) 쓰지 않는다
- 집어 옮기기 노드 `arm_pick.py` — 접근·하강·파지·이동·놓기 9단계. **3층 쌓기 성공**
  (높이 0.1 mm 이내, xy 층당 약 15 mm 쏠림). 파지는 DetachableJoint로 보조한다 —
  위치 제어 시뮬 그리퍼는 쥐는 힘을 못 줘서 블록이 빠진다. 공구 길이를 IK 안에 넣어
  배치 오차를 55 mm → 13 mm로 줄였다
- `tools/calibrate_arm.py` — 공식 팔 IK 부호를 시뮬 TF로 실측 비교하는 도구
- `tools/ik_server.py`에 팔 IK·FK 지원 추가 (ROS 없는 ARM64 컨테이너용 `geometry_msgs` 대체물 포함),
  연결을 여러 개 받도록 스레드 처리
- 젠가 블록 3개(75×25×15 mm, 16 g)를 방 월드 작업대에 배치

### Changed
- Isaac 참값 stamp(10-18, 미검증 — GPU 사용 중): 브리지가 `/sim/pose_info`에 시뮬 시각을 싣고 `isaac_services_node`가 그 시각으로 `/sim/ground_truth`를 찍는다. 전엔 노드 시계라 stamp가 1 s 단위로 뭉쳐 가방 분석이 안 됐다
- 시뮬 배터리·보드 위치(10-16, 사용자 요청): 공식 설명서 사진으로 배터리는 바닥판 안쪽 칸, 보드는 팔 반대쪽 2층임을 확인 → `hardware.py` 배터리 상자 중심 (0, 0, 0.030) → (0.011, 0, 0.014), 새 `JETSON` 덩어리 176 g(Orin Nano 가정)을 (−0.040, 0, 0.065)에. 나머지 질량은 0.75 → 0.57 kg. 근거는 `docs/3-사실과출처/하드웨어.md` 설명서 절
- Isaac 백엔드를 **Isaac Sim 6.1**로 (ADR-0008): 드라이버 595에서 5.1·4.5가 `librtx.scenedb`로 죽는다. `Dockerfile.isaac` Python 3.12 + `isaacsim 6.1.0.0`(22.04·Humble 유지), ROS 라이브러리 `isaacsim.ros2.core/humble`, deprecated 센서 확장을 시작 때 `--enable`. 6.1 USD(중첩 링크·강체 아닌 `base_footprint`)에 맞춰 충돌 추리기를 강체 조상 이름으로, 참값을 articulation 루트에서 계산. 계약 20/20, 실시간 계수 0.71, 20초 0.855 m 전진. 2026-10-10 다시 확인: 계약 20/20(0.69), vx 0.04 시뮬 10 s 59.3 mm/s (실험-0017 "6.1 재확인"). 5.1 이미지는 PC 재설치 뒤 남아 있지 않다. 문서의 Isaac 판 표기를 6.1로 (실행환경·확인한사실·SETUP·COMMANDS·SIMULATION·규칙) 순간이동·파지 보조 동작, `odom_check` 회전 99%·직진 100%·옆 101% (5.1과 같음)
- 걷기 기본 속도(직진·회전)를 `rospider_locomotion/config/walk.yaml` 한 곳으로 — route_drive·scatter_task·odom_check·terrain_test·teleop_wasd_node가 읽는다. 문서의 숫자는 위치로 바꿈
- 문서 규칙: `related`는 한 방향만, 사실·공용 값은 한 곳에만 둔다 (CLAUDE.md, AGENTS.md 5절)
- 흩뿌린 젠가 회귀(공식 걸음 뒤, 참값 없음): 9개 다 쌓음, 21.3분, **5 mm 안 3/9** — 1·2층이 로봇 쪽으로 3~10 mm 밀림 (참값 판 7/9). `/odom` 흐름은 고쳐짐 (실험-0015)
- 걷기 명령 0.04 → **0.027 m/s** (≈ 50 mm/s, 공시 30~50): 제어기를 열린 루프로 바꾼 뒤 Gazebo에서 몸이 명령의 약 1.9배로 걷는다 (0.04에 75 mm/s). `scatter_task` SPEED 0.027·미세 0.013, `teleop_wasd_node`, `terrain_test`, `odom_check`, `route_drive`, Nav2 최고 속도 (실험-0016)
- `check_style.py`에 AST 검사 (회의 8, 규칙.md 3부): 모듈·클래스 수준 공개 함수의 docstring, 인자·반환 타입 힌트(`noqa: ANN` 제외), `bool` 인자 `is_`·`has_` 접두. 위반 11곳 고침 (`move_arm(is_folded)`, `scatter_task`의 `is_truth`·`is_sideways`·`is_stop_at_lead`·`is_holding` 등)
- 실행 가이드(SIMULATION·COMMANDS·SETUP, ko/en)를 새 패키지·`rospider_bringup sim.launch.py`·`contract_check`·Isaac 백엔드 절차로. MuJoCo 절은 보류 표시, ADR은 링크 대신 글로 (로컬 결정기록)
- Isaac 백엔드를 Gazebo와 같은 계약으로 (회의 4): 시뮬 URDF → USD, `topic_based_ros2_control` + 같은 제어기, RGB-D 카메라(640×400, 73.8°, 12 Hz), 라이다 500빔, `/sim/*` 참값·순간이동·파지 보조(`isaac_services_node` 중계), 월드 SDF 상자. `contract_check` 20/20 (시뮬 시각 판정으로 바꿈). JTC `open_loop_control: true`(두 백엔드), 질량 0 링크 1e-4 kg (팔 처짐 원인, 이슈-0005), Isaac 다리 오도메트리 배율 `gait_isaac.yaml` (실험-0017)
- 보행 궤적을 공식 `CmdVelGenerator`(`move.py`)로 (회의 4-1·4-4): IK 서버 `cmd_vel` 요청, `gait_node trajectory: official`(기본), 명령을 공식 한계 0.12/0.10/0.6으로 자름. 예전 자체 궤적(보폭 700 mm/(m/s), 주기 1.6 s)이 시뮬마다 속도가 10배 다르던 원인. 몸은 명령의 1.25배(앞뒤)·1.07배(옆)로 걷는다 — 다리 오도메트리 배율 0.63·0.53(작업 자세 0.65·0.47), 작업·조종 걷기 명령 0.04 m/s(≈50 mm/s, 공시 30~50) (실험-0016)
- 패키지 세분화 (회의 3, ADR-0007): `rospider_sim`을 `rospider_sim_description`(래퍼 xacro·시뮬 URDF)·`rospider_gazebo`·`rospider_isaac`·`rospider_locomotion`·`rospider_navigation`으로 나누고, `rospider_interfaces`(SetModelPose·GraspAssist·ModelPoses)·`rospider_sim_client`·`rospider_bringup`(`sim.launch.py backend:=gazebo|isaac`, `contract_check`)을 새로. 작업 코드는 `ign`을 부르지 않고 백엔드 계약(`/sim/*` 토픽·서비스)만 쓴다. Isaac 쪽은 `topic_based_ros2_control` launch까지 (브리지는 아직). IK 서버를 docker compose `ik` 서비스로
- 개발 구조를 ROS 2 Humble + Gazebo Fortress 기반으로 확정: 작업·인식·팔 코드를 `rospider_sim/tools`(ROS 노드 아님)에서 기능별 패키지로 옮김 (`git mv`). 명령이 `python3 tools/scatter_task.py` → `ros2 run rospider_task scatter_task`로 바뀜
- 흩뿌린 젠가(참값 없음) 19.3 → 17.2분: 팔 이동 0.8 s(밀기 1.2 s 그대로 — `arm_pick_node push_seconds`), 걷는 동안 다음 보기 자세로 팔 옮겨 두기, 서보 한 걸음 0.45 m, 금지 구역 밖까지만 물러나기. 파지 보조 전부 떼기는 띄워 둔 노드에서 처음 한 번만, 빈손이면 그 자리에서 다시 보고 한 번 더 — 9/9 17.1분. 탑 맞추기 허용을 10 mm·2°로 넓혔다가 1층이 밀린 판이 나와 4 mm·1°로 되돌림 (실험-0015)
- 흩뿌린 젠가(참값 없음) 9/9 20.1 → 19.3분: 탑 0.7 m 앞에서 탑을 봤으면 진입점에서 다시 보지 않는다, 팔 노드를 한 번 띄워 계속 쓴다 (실험-0015)
- `arm_pick_node`: 파라미터 읽기를 `load_parameters()`로 떼어 띄워 둔 노드가 매번 다시 읽는다, 시작 대기 `start_wait`(기본 1.0 s), 다른 context의 실행기로도 돈다. `ros2 run`으로 한 번 쓰는 방식은 그대로
- 멀리 갈 때 제자리에서 먼저 돌지 않고 걸으며 동시에 돈다 (`scatter_task.Walker.go`) — 0.8 m + 180°가 21.5 → 16 s
- `ekf_legged.yaml`: rf2o 회전율을 뺐다 — 회전은 자이로만. rf2o가 제자리 회전을 −379°에 −115~−196°로 세어 /odom이 한 바퀴에 14° 덜 돌았다 (막힌 곳 119)
- 그리퍼 손가락 관절(`*_out_joint`) 힘 상한 0.59 → 5 N·m (평행사변형 구조 흉내), 젠가 블록 16 → 13 g (나무 밀도 추정), 젠가 집는 높이 19 → 24 mm·닫는 명령 −0.25 → −0.235 (실험-0013)
- 이슈-0003 해결로 닫음. Fortress의 DART 판을 6.13 → 6.12.1로 바로잡음
- 다리 오도메트리 미끄러짐 배율 0.76·0.58 → 0.68·0.51 (3.2 kg에서 두 번 잰 평균)
- 시뮬 하드웨어 정의 `tools/hardware.py` (Gazebo·MuJoCo·Isaac 공통): 관절별 서보 한계 (다리·어깨 HX-35H 3.43 N·m, 팔 몸통 회전 HTS-20H 1.96, 팔꿈치·손목·그리퍼 HX-12H 1.18), joint1 ±120°, 공식 URDF 중복 질량(leg_center·end, 0.62 kg) 제거, 서보·배터리 질량을 제자리에, 총 3.2 kg. 젠가 9개 다시 통과 (2.8 mm·2.5° 안)
- 젠가 2·3층 셋째 블록: 20 mm 떼어 놓으면 아래층 끝 밖이라 떨어졌다. 끝 쪽(31 mm)을 쥐고 긴 축으로 16 mm 비켜 이웃 옆에 놓은 뒤, 닫은 그리퍼로 끝면을 민다 (`arm_pick_node` `grip_offset`·`push_open`) — 9개 모두 2.1 mm·2.2° 안
- Nav2 기본 제어기를 Rotation Shim + RPP로 (`nav2_legged.yaml`, DWB는 `DWB` 블록에 남김) — 같은 지도·목표에서 23 s / 67 s, DWB 38 s / 97~116 s
- 방 지도 `maps/room`을 새로: 자이로 편향 보정 뒤 스캔 매칭을 끄고 걸으며 만듦 — 예전 지도는 치운 작업대가 남고 벽 하나를 못 덮었다. 새 지도는 벽·기둥 면 62~100 % 덮음, 최대 오차 0.36 m
- 시뮬 IMU 노드가 멈춰 있을 때 자이로 편향을 잡아 뺀다 (실기체 `imu_calib` `apply_calib`와 같은 일). 제자리 30 s yaw 흐름 약 1° → 0.03°, 5분 걷기 뒤 /odom yaw 오차 약 0°
- 시뮬 센서 잡음: 라이다 σ 2 cm, IMU 자이로 σ 0.001 rad/s·편향, 가속도 σ 0.02 m/s² (추정). Nav2 코스트맵 `obstacle_min_range` 0.3 m — 잡음으로 자기 다리 반사가 몸 안에 찍혀 계획이 막혔다
- Nav2 기본 설정을 `nav2_legged.yaml`로 (DWB 목표 허용오차 사슬, 회전·가속 한계, 몸 반경, AMCL 갱신) — 목표 (0.8, 0) 392 s 실패 → 82~86 s 성공, 오차 3 cm (실험-0011). 공식 값은 `params:=`로
- 시뮬 깊이 카메라를 Aurora930 사양으로 (640×400, 수평 71°, 깊이 0.3~3 m)
- 팔 좌표 변환에 몸통 높이·롤·피치 반영 (작업 자세에서 4 mm 높고 1.6° 숙는다), 밀기 2 mm 더
- 제자리 회전 호도 보폭 상한(65 mm)으로 — 회전 약 0.25 rad/s에서 포화
- 문서의 다리 서보 HX-35HM → **HX-35H** 정정 (52 g, 회전 25·정지 35 kg·cm)
- 보행 보폭 상한 120 → 65 mm (공식 설명서 범위 0~65). 평지 0.1 m/s 명령에 63 mm/s
- arm_pick 그리퍼 값을 손가락 표면 기준으로: 열기 0.0 → +0.2 (44 mm), 닫기 −0.62 → −0.25, 놓기 −0.28 → −0.16
  (−0.28은 표면 20 mm라 25 mm 블록을 놓지 않았다), `grasp_height` 0.026 → 0.019 (손끝이 공구점 아래 31 mm가 아니라 23 mm)
- 방 월드: 작업대를 치우고 바닥 네모, 젠가 6 → 9개
- 팔 IK: 해석해를 URDF 관절 원점 그대로의 순기구학(`forward_exact`)으로 뉴턴 보정한다. 해석해만 쓰면
  (joint5 옆 2.8 mm, joint4 0.83° 기울기를 무시) 공구점이 최대 5.2 mm 틀려 블록이 6~10 mm 어긋났다 → 0.4 mm
- Gazebo: 팔·그리퍼 관절 한계를 실기체 서보 사양으로 (1000 N·m·10 rad/s → HTS-20H 1.96 N·m·5.8 rad/s,
  그리퍼는 두 손가락이 나눠 0.98 N·m — 그리퍼 서보 모델은 미확인이라 추정)
- 문서 폴더 1~5를 `docs/` 아래로 옮겼다 (`docs/1-따라하기` … `docs/5-막힌것`). 루트에는 표준 파일·코드만 남긴다. `결정기록/`(로컬 전용)은 루트 그대로
- **RobosEasy 코드 컨벤션 적용** ([출처](docs/3-사실과출처/출처-roboseasy-컨벤션.md)).
  git: `main`/`develop`/`feature/*` 브랜치, `Tag: 한줄 설명` 커밋, SemVer 태그 (CONTRIBUTING).
  Python: 탭 들여쓰기·80칸·타입 힌트·Google Docstring·`is_`/`has_`·`*_callback`·`*Node` (규칙.md 3부).
  도구: `.style.yapf`, `.editorconfig`, `check_style.py`(CI). ROS 표준 토픽 이름 등 예외는 규칙.md 3부
- 노드 이름을 실행파일과 같게 (`gait_node`, `teleop_wasd_node`, `arm_pick_node`), `gait.yaml` 최상위 키 `gait_node`
- 개발 컨테이너에 팀 alias (`cw`·`cb`·`cbs`·`sb`·`rt` …, `docker/roboseasy_bashrc.sh`)
- 실행파일 이름에 `_node` 접미사 (RobosEasy 컨벤션): `teleop_wasd` → `teleop_wasd_node`, `arm_pick` → `arm_pick_node`
- **폴더 구조를 다섯 개로 단순화** — 번호가 붙은 한국어 이름으로 바꿨다.
  `1-따라하기`(공식 재현) · `2-우리가한것`(실험 + 실행방법) · `3-사실과출처`(사실 + 근거) ·
  `4-메모`(확정 전) · `5-막힌것`(오래 막힌 문제). 문서 폴더 6개가 5개로 줄고,
  `docs/`·`reference/`·`drafts/`·`experiments/`·`reproduce/`·`guide/`가 여기로 흡수됐다.
  규칙 문서 2개는 루트 `규칙.md` 하나로 합쳤다
- 이슈-0001 해결 — Fortress에서 시뮬이 멈추던 원인은 충돌 형상이었다(원본 메시 158만 삼각형).
  gdb로 스택을 떠 보니 교착이 아니라 DART의 LCP 솔버가 갈리는 중이었다.
  `tools/make_sim_urdf.py`가 충돌을 발끝 구 6개로 바꾼다 — 실시간 계수 0.003 → **0.99**
- Gazebo Fortress(22.04/Humble) 이식 완료 — 월드 플러그인 이름, `<physics type>`, 렌더 엔진,
  센서 프레임 태그, 브리지(YAML 대신 인자 2개 노드)를 Fortress 기준으로 바꿨다.
  보행 확인: 20초에 1.25 m (62 mm/s, 공시 30~50 mm/s)
- Isaac Sim 5.1 이미지 빌드 완료 (`rospider-isaac:humble`, 9.5GB) — 5.1은 Python 3.11을 요구해
  deadsnakes로 3.11을 따로 넣고 그 인터프리터로 venv를 만든다. ROS는 3.10 그대로 둔다
- **개발 컨테이너를 Ubuntu 22.04 + ROS 2 Humble로 되돌림** — 실기체·공식 위키와 같은 배포판.
  Isaac Sim은 5.1 (22.04의 Python 3.10과 맞는다). Gazebo는 Fortress.
  24.04/Jazzy 판은 `docker/Dockerfile.jazzy`로 남겨 뒀다 (그 환경의 결과는 docs/2-우리가한것/에 기록)
- 문서 구조 재편 — 폴더를 역할별로 나눴다.
  `docs/3-사실과출처/`(확정된 사실·규칙) · `docs/1-따라하기/`(공식 튜토리얼 재현) · `docs/2-우리가한것/`(우리가 해 본 것) ·
  `docs/3-사실과출처/`(외부 자료 출처) · `docs/4-메모/`(확정 전). 공식 재현과 우리 실험을 섞지 않는다
- 번역·재현의 기준 문서를 **Jetson Nano판 위키**로 명시 (Ubuntu 22.04 + ROS 2 Humble, 12장)
- `sources/`를 `docs/3-사실과출처/`로 옮기고 추적 대상에 포함. 원문 스냅샷만 `docs/3-사실과출처/snapshots/`로 제외
- 확정 전 문서 5개(03·04·05·06·13)를 `docs/4-메모/`로 이동. 삭제하지 않는다
- 결정 기록(`결정기록/`)을 저장소에서 제외 — 로컬 보관. 그래프 검사는 `adr-` 참조를 건너뛴다
- 문서 정리 — 확인한 사실만 모은 `docs/3-사실과출처/확인한사실.md` 신설, 출처는 `docs/3-사실과출처/` 폴더로 분리.
  개인·팀·고객사 명칭 제거. 문의 문안 초안 삭제.
  확정되지 않았거나 지난 문서는 상태로 구분 (03·04·13 archived, 06 draft)
- URDF 질량과 공시 무게 비교를 정정 — "1.66 kg은 실측 3.2 kg의 52%"는 오해를 준다.
  공시 3.2 kg은 상품 페이지의 "Product weight (Ultimate Kit)", 즉 조립 완제품 무게이고,
  URDF에는 배터리·컨트롤러 링크가 아예 없으며 다리 서보 18개(HX-35HM 71g×18=1.278kg)보다
  다리 전체 질량(0.424kg)이 가볍다. 키트 등급 차이로는 설명되지 않는다 (docs/3-사실과출처/02)
- 팀 목표를 개념 실증 데모에서 교육자료 제작(따라하기·한국어화·강의 영상)으로 전환 — ADR-0004.
  젠가 적층은 검토했던 안으로 격하, 시뮬레이션은 송연이팀 담당
- 개발 컨테이너를 ROS 2 Humble(22.04)에서 **Jazzy(24.04) + Gazebo Harmonic**으로 전환 — ADR-0005.
  24.04에서 깨지던 것들을 함께 고침: `run.sh`의 readonly `UID`, 없어진 `libgl1-mesa-glx`,
  PEP 668 pip 충돌(open3d 제거), UID 1000 중복으로 인한 `dev` 사용자 생성 실패,
  비대화형 셸에서 ROS가 안 잡히던 문제(`/etc/profile.d`)
- 컨트롤러 "Orin Nano Super 8GB 확정"을 미확정으로 되돌림 — 구매 전이고 보유 Dev Kit 활용안을 검토 중
- 로드맵을 9/22 줌미팅(M0) 기준으로 재배치
- AGENTS.md 확정 사실 갱신. 조회로 확인한 사실: 가격은 키트+컨트롤러 가산 구조,
  포장 목록 이미지상 키트 차이는 카메라·음성 모듈, 공식 위키 11장 73절·컨트롤러별 3판,
  공개 GitHub 브랜치는 `Jetson_Nano_ROS2` 하나, 팔 IK는 `.so` 바이너리만 공개
- `.gitignore`와 `check_graph.py` 검사 제외에 `ws/hiwonder_rospider/` 추가 — 공식 저장소 클론 위치.
  제외하지 않으면 클론 안의 README가 front matter 오류를 낸다
- 태스크를 용접에서 픽앤플레이스로 변경 — 확인 결과 용접은 범위 밖
- 컨트롤러를 Orin Nano Super 8GB로 확정 — "Jetson Nano 8GB"는 존재하지 않는 조합
- 접촉 감지 방식 재검토 — 버스 서보가 전류·토크를 피드백하지 않아
  운동량 관측기 기반 추정 불가

### Removed
- 수업 과제 `physical_class/`를 저장소에서 뺌(`.gitignore` 통째). 과제는 별도 공개 저장소 https://github.com/donghee-ai/rospider-sensor-fusion 에서 관리 — 프로젝트와 섞이지 않게. 이전 내용은 git 이력에
- `rospider_gazebo/sim_truth.py` (예전 `rospider_sim.sim_truth`): 참값 읽기가 백엔드 계약 `rospider_sim_client.sim_client`로 옮겨 가 쓰는 곳이 없다. `show_jenga.sh`·`stop_sim.sh`는 새 패키지(`rospider_bringup`)로
- 야간 작업 일지(`docs/4-메모/14-야간자율작업.md`) — **원장은 이 CHANGELOG 하나만** 둔다. 결과는 실험 문서(0008~0015)에 있고 일지는 git 이력에
- `docker/Dockerfile.jazzy`·`Dockerfile.isaac-jazzy` — 개발을 Humble로 확정해 안 쓴다 (git 이력에)
- 젠가 데모 3주 로드맵(M0 URDF 확보 ~ M6 데모 리허설) — 방향 전환(ADR-0004)
- 용접 심 트래킹 관련 설계 — 범위 밖. 참고자료만 보존
- VeriGraph 기반 플래닝 — 보류. 3×3 적층은 순서가 고정이라 플래너가 불필요.
  목표 가변 또는 실패 복구를 태스크에 넣을 때 재검토

---

<!--
main에 버전 태그(v + SemVer, CONTRIBUTING 4절)를 붙일 때 위 [Unreleased] 내용을 아래로 내린다.

## [v0.1.0] - YYYY-MM-DD

### Added
- ...
-->
