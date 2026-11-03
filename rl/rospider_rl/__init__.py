"""ROSpider 강화학습 보행 — Isaac Lab 3.0 태스크 등록.

세 태스크를 gym에 등록한다 (ADR-0014, 실험-0028):

- ``Rospider-Flat-v0``   평지, 지형 교육과정 없음 — 사전(공식 삼각보행)과 잔차가 맞는지 보는 단계
- ``Rospider-Rough-v0``  험지 교육과정 (울퉁불퉁·단·계단·경사) — 본 학습
- ``Rospider-Stairs-v0`` 단·계단 비중을 키운 교육과정 — 높은 단 오르기
- ``Rospider-Step-v0``   1차 목표(5~6 cm 단): 단 상한 7.1 cm — Rough 체크포인트에서 이어 학습
- ``Rospider-Step-Narrow-v0`` 같은 지형, r9~r16 행동 폭 — 그 체크포인트 이어 학습·채점용
- ``Rospider-Step-Base-v0`` 같은 지형, r9 보상·행동 폭 그대로 — r9 이어 학습 대조군
- ``Rospider-Step-Edge-v0``   Step-Narrow + 리셋 ±0.4 m — 단 가장자리 정지 출발 학습
- ``Rospider-Step-Clean-v0``  Step-Edge + 걸림 벌점 −1.0·발 들기 6.5 cm — 벽에 안 비비기
- ``Rospider-Step-Start-v0``  Step-Clean + 리셋 30 % 단 코앞 정지 출발, 몸통 접촉 −5
- ``Rospider-Step-Transfer-v0`` Step-Start + 평지 15 %·서보 강성·감쇠 무작위화 (sim2sim)
- ``Rospider-Step-Smooth-v0``  Step-Transfer + 행동 변화율·크기 벌점 (구동기 이용 걸음 금지)
- ``Rospider-Step-Stiff-v0``   Step-Transfer + 딱딱한 서보(kp 200) — 공식 스택 서보처럼
- ``Rospider-Step-Robust-v0``  Step-Stiff + 몸통 충돌 −20·떨림 억제·계단 모양 다양화
- ``Rospider-Step-Implicit-v0`` Robust + PhysX 암시적 드라이브 구동기 (ADR-0018)
- ``Rospider-Step-Soft-v0``   Implicit + 강성 60·토크 벌점 10배 (내부 긴장 줄이기)
- ``Rospider-Step-Real-v0``   Implicit + 토크 한계 2.45(회전 토크)·토크 벌점 10배 — 실물 서보
- ``Rospider-Stairs10Real-v0`` Step-Real + 단 10.7 cm·잔차 0.5·몸 높이 한쪽 벌점 (2차 목표)
- ``Rospider-Stairs16Real-v0`` Stairs10Real + 단 16.6 cm + 앞 높이 지도
- ``Rospider-Stairs19Real-v0`` Stairs16Real + 단 19 cm + 단마다 높이 다른 계단(참)
- ``Rospider-Stairs19Track-v0`` Stairs19Real + 직선 계단 트랙(양옆 뚫림)·지형 기준 발 들기·좌우 대칭
- ``Rospider-Course-v0`` Stairs19Track + 평지·험지·계단 코스, 가닥 따라가는 명령, 평지 흔들림 벌점
- ``Rospider-Step-DR-v0``     Robust + 넓은 서보·마찰 무작위화 (sim2sim)
- ``Rospider-Stairs10R-v0``   Robust + 단 10.7 cm·잔차 0.5·몸 높이 한쪽 벌점 (2차 목표 다시)
- ``Rospider-Stairs16R-v0``   Stairs10R + 단 16.6 cm + 앞 높이 지도
- ``Rospider-Stairs10-v0``    2차 목표 1단계: 단 10.7 cm, 몸 높이 자유, 잔차 0.5 (ADR-0016)
- ``Rospider-Stairs10V-v0``   Stairs10 + 앞 높이 지도 — 눈이 8~10 cm 멈춤을 푸는지
- ``Rospider-Stairs16-v0``    2차 목표 2단계: 단 16.6 cm + 앞 높이 지도 관측 (ADR-0016)

Isaac Lab 3.0의 통합 CLI(``isaaclab.cli.train``)는 ``--external_callback``으로 바깥 패키지의
등록 함수를 부른다. ``rospider_rl.register``가 그 콜백이다 (rl/scripts/train.py).
"""
import sys

import gymnasium as gym

# 보상 합을 0 아래로 자르는 우리 환경 (env.py) — legged_gym only_positive_rewards
ENTRY_POINT = 'rospider_rl.env:RospiderRLEnv'
TASKS = {
	'Rospider-Flat-v0': ('rospider_rl.env_cfg:RospiderFlatEnvCfg',
		'rospider_rl.agent_cfg:RospiderFlatPPORunnerCfg'),
	'Rospider-Rough-v0': ('rospider_rl.env_cfg:RospiderRoughEnvCfg',
		'rospider_rl.agent_cfg:RospiderRoughPPORunnerCfg'),
	'Rospider-Stairs-v0': ('rospider_rl.env_cfg:RospiderStairsEnvCfg',
		'rospider_rl.agent_cfg:RospiderRoughPPORunnerCfg'),
	'Rospider-Step-v0': ('rospider_rl.env_cfg:RospiderStepEnvCfg',
		'rospider_rl.agent_cfg:RospiderRoughPPORunnerCfg'),
	'Rospider-Step-Narrow-v0': (
		'rospider_rl.env_cfg:RospiderStepNarrowEnvCfg',
		'rospider_rl.agent_cfg:RospiderRoughPPORunnerCfg'),
	'Rospider-Step-Edge-v0': (
		'rospider_rl.env_cfg:RospiderStepEdgeEnvCfg',
		'rospider_rl.agent_cfg:RospiderRoughPPORunnerCfg'),
	'Rospider-Step-Clean-v0': (
		'rospider_rl.env_cfg:RospiderStepCleanEnvCfg',
		'rospider_rl.agent_cfg:RospiderRoughPPORunnerCfg'),
	'Rospider-Step-Start-v0': (
		'rospider_rl.env_cfg:RospiderStepStartEnvCfg',
		'rospider_rl.agent_cfg:RospiderRoughPPORunnerCfg'),
	'Rospider-Step-Transfer-v0': (
		'rospider_rl.env_cfg:RospiderStepTransferEnvCfg',
		'rospider_rl.agent_cfg:RospiderRoughPPORunnerCfg'),
	'Rospider-Step-Smooth-v0': (
		'rospider_rl.env_cfg:RospiderStepSmoothEnvCfg',
		'rospider_rl.agent_cfg:RospiderRoughPPORunnerCfg'),
	'Rospider-Step-Stiff-v0': (
		'rospider_rl.env_cfg:RospiderStepStiffEnvCfg',
		'rospider_rl.agent_cfg:RospiderRoughPPORunnerCfg'),
	'Rospider-Step-Robust-v0': (
		'rospider_rl.env_cfg:RospiderStepRobustEnvCfg',
		'rospider_rl.agent_cfg:RospiderRoughPPORunnerCfg'),
	'Rospider-Step-Implicit-v0': (
		'rospider_rl.env_cfg:RospiderStepImplicitEnvCfg',
		'rospider_rl.agent_cfg:RospiderRoughPPORunnerCfg'),
	'Rospider-Step-Soft-v0': (
		'rospider_rl.env_cfg:RospiderStepSoftEnvCfg',
		'rospider_rl.agent_cfg:RospiderRoughPPORunnerCfg'),
	'Rospider-Step-Real-v0': (
		'rospider_rl.env_cfg:RospiderStepRealEnvCfg',
		'rospider_rl.agent_cfg:RospiderRoughPPORunnerCfg'),
	'Rospider-Step-DR-v0': (
		'rospider_rl.env_cfg:RospiderStepDREnvCfg',
		'rospider_rl.agent_cfg:RospiderRoughPPORunnerCfg'),
	'Rospider-Stairs10Real-v0': (
		'rospider_rl.env_cfg:RospiderStairs10RealEnvCfg',
		'rospider_rl.agent_cfg:RospiderRoughPPORunnerCfg'),
	'Rospider-Stairs16Real-v0': (
		'rospider_rl.env_cfg:RospiderStairs16RealEnvCfg',
		'rospider_rl.agent_cfg:RospiderRoughPPORunnerCfg'),
	'Rospider-Stairs19Real-v0': (
		'rospider_rl.env_cfg:RospiderStairs19RealEnvCfg',
		'rospider_rl.agent_cfg:RospiderRoughPPORunnerCfg'),
	'Rospider-Stairs19Track-v0': (
		'rospider_rl.env_cfg:RospiderStairs19TrackEnvCfg',
		'rospider_rl.agent_cfg:RospiderRoughPPORunnerCfg'),
	'Rospider-Course-v0': (
		'rospider_rl.env_cfg:RospiderCourseEnvCfg',
		'rospider_rl.agent_cfg:RospiderRoughPPORunnerCfg'),
	'Rospider-Stairs10R-v0': (
		'rospider_rl.env_cfg:RospiderStairs10REnvCfg',
		'rospider_rl.agent_cfg:RospiderRoughPPORunnerCfg'),
	'Rospider-Stairs16R-v0': (
		'rospider_rl.env_cfg:RospiderStairs16REnvCfg',
		'rospider_rl.agent_cfg:RospiderRoughPPORunnerCfg'),
	'Rospider-Stairs10-v0': (
		'rospider_rl.env_cfg:RospiderStairs10EnvCfg',
		'rospider_rl.agent_cfg:RospiderRoughPPORunnerCfg'),
	'Rospider-Stairs10V-v0': (
		'rospider_rl.env_cfg:RospiderStairs10VisionEnvCfg',
		'rospider_rl.agent_cfg:RospiderRoughPPORunnerCfg'),
	'Rospider-Stairs16-v0': (
		'rospider_rl.env_cfg:RospiderStairs16EnvCfg',
		'rospider_rl.agent_cfg:RospiderRoughPPORunnerCfg'),
	# 대조군: r9 보상 + 고친 끝냄·지형만 (보상 합 자르기 없음)
	'Rospider-Rough-Base-v0': ('rospider_rl.env_cfg:RospiderRoughBaseEnvCfg',
		'rospider_rl.agent_cfg:RospiderRoughPPORunnerCfg'),
	'Rospider-Step-Base-v0': ('rospider_rl.env_cfg:RospiderStepBaseEnvCfg',
		'rospider_rl.agent_cfg:RospiderRoughPPORunnerCfg'),
}
BASE_ENTRY_POINT = 'isaaclab.envs:ManagerBasedRLEnv'


def register() -> list[str]:
	"""태스크를 gym에 등록한다. Isaac Lab CLI 콜백: 안 쓴 인자를 돌려준다."""
	for task_id, (env_cfg, agent_cfg) in TASKS.items():
		if task_id in gym.registry:
			continue
		entry = BASE_ENTRY_POINT if task_id.endswith('Base-v0') else ENTRY_POINT
		gym.register(
			id=task_id, entry_point=entry, disable_env_checker=True,
			kwargs={
				'env_cfg_entry_point': env_cfg,
				'rsl_rl_cfg_entry_point': agent_cfg,
				'default_agent': 'rsl_rl',
			})
	return sys.argv[1:]
