"""삼각보행 사전(prior) — 정책이 잔차를 얹는 기준 보행.

육족은 서 있는 것이 안정이라 PPO를 맨바닥에서 시작하면 서기만 배운다
(ShauryaSen/hexapod-locomotion, psu-LiBR, chenpeiting/spider가 모두 선행 보행을
씀 —docs/3-사실과출처/리서치-RL보행저장소.md). Lee 2020·Kim 2026처럼 손 설계 보행 위에
관절 잔차를 학습한다 (리서치-RL보행문헌.md 3·5절).

보행은 공식 삼각보행과 같은 꼴이다: 다리 셋(LF·RM·LR)과 셋(RF·LM·RR)이 반주기씩
엇갈려 들고 디딘다. 관절 공간 사인파라 IK가 필요 없고 GPU에서 벡터로 돈다:

- 들기(swing, sin θ > 0): femur·tibia를 ``LIFT`` 만큼 접어 발을 든다
- 흔들기: coxa가 −cos θ를 따라 스윙 중 앞으로, 디딤 중 뒤로 — 몸이 앞으로 간다
- 명령: 앞뒤 속도가 coxa 진폭을, 회전이 좌우 차이를 정한다. 옆걸음은 잔차에 맡긴다

상수는 ``gait_params.py``(torch 없음 — 배포 노드와 공유). 부호(``LIFT_SIGN``,
``SWING_SIGN``)는 URDF 관절 축에 달려 있어 ``scripts/calib_gait.py``로 시뮬에서 정한다.
"""
import math

import torch

from . import gait_params as gp
from .gait_params import LEFT, LEGS, TRIPOD_PHASE


class TripodGait:
	"""위상 하나(환경마다)로 다리 18개의 관절 오프셋을 낸다.

	Args:
	    num_envs: 환경 수.
	    device: torch 장치.
	    joint_order: 구동기 관절 순서 (``coxa_LF_joint`` …) — 오프셋 열 순서.
	    lift_femur, lift_tibia: 발 들기 진폭 (rad). 기본은 gait_params —
	        예전 체크포인트(r9~r16, 0.25)에서 이어 학습할 때만 바꾼다.
	"""

	def __init__(
		self, num_envs: int, device: str, joint_order: list[str],
		lift_femur: float = gp.LIFT_FEMUR, lift_tibia: float = gp.LIFT_TIBIA,
	) -> None:
		self.num_envs = num_envs
		self.device = device
		self.phase = torch.zeros(num_envs, device=device)
		self.freq_hz = gp.FREQ_HZ
		self.lift_femur = lift_femur
		self.lift_tibia = lift_tibia
		n = len(joint_order)
		self._leg_phase = torch.zeros(n, device=device)
		self._side = torch.zeros(n, device=device)
		self._is_coxa = torch.zeros(n, device=device)
		self._is_femur = torch.zeros(n, device=device)
		self._is_tibia = torch.zeros(n, device=device)
		for i, name in enumerate(joint_order):
			part, leg, _ = name.split('_')
			self._leg_phase[i] = TRIPOD_PHASE[leg]
			self._side[i] = LEFT[leg]
			self._is_coxa[i] = float(part == 'coxa')
			self._is_femur[i] = float(part == 'femur')
			self._is_tibia[i] = float(part == 'tibla')
		assert set(leg for _, leg, _ in (n.split('_') for n in joint_order)) \
			== set(LEGS)
		# 다리 순서(LEGS)의 삼각 위상 — 접촉 센서 몸 순서와 같다 (tibla_LF…RR)
		self.leg_phases = torch.tensor(
			[TRIPOD_PHASE[leg] for leg in LEGS], device=device)

	def reset(self, env_ids: torch.Tensor | slice | None) -> None:
		"""위상을 무작위로 (정책이 어느 위상에서든 시작하게)."""
		ids = self.as_index(env_ids)
		self.phase[ids] = torch.rand(len(ids), device=self.device) * 2 * math.pi

	def as_index(self, env_ids: object) -> torch.Tensor:
		"""환경 번호를 텐서로 (None·slice·warp 배열도 받는다)."""
		if env_ids is None or isinstance(env_ids, slice):
			index = torch.arange(self.num_envs, device=self.device)
			return index if env_ids is None else index[env_ids]
		if hasattr(env_ids, 'torch'):
			return env_ids.torch
		return torch.as_tensor(env_ids, device=self.device)

	def step(self, dt: float, command: torch.Tensor) -> torch.Tensor:
		"""위상을 dt만큼 돌리고 관절 오프셋 (num_envs, 18)을 낸다.

		Args:
		    dt: 제어 주기 (s).
		    command: (num_envs, 3) — vx, vy, ωz (base 틀).
		"""
		vx, wz = command[:, 0], command[:, 2]
		moving = (command[:, :2].norm(dim=1) > gp.MOVE_THRESHOLD) \
			| (wz.abs() > gp.MOVE_THRESHOLD)
		self.phase = torch.where(
			moving,
			(self.phase + 2 * math.pi * self.freq_hz * dt) % (2 * math.pi),
			self.phase)
		theta = self.phase[:, None] + self._leg_phase[None, :]
		lift = torch.clamp(torch.sin(theta), min=0.0) * moving[:, None]
		# 좌우 다리의 접선 속도: 회전은 좌우 차로
		left_speed = vx - wz * gp.TURN_HALF_WIDTH
		right_speed = vx + wz * gp.TURN_HALF_WIDTH
		speed = torch.where(
			self._side[None, :] > 0, left_speed[:, None], right_speed[:, None])
		amplitude = torch.clamp(
			speed * gp.SWING_PER_MPS, -gp.SWING_MAX, gp.SWING_MAX,
		) * moving[:, None]
		swing = -torch.cos(theta) * amplitude * gp.SWING_SIGN \
			* self._side[None, :]
		offset = (
			self._is_coxa[None, :] * swing
			+ self._is_femur[None, :] * gp.LIFT_SIGN * self.lift_femur * lift
			+ self._is_tibia[None, :] * gp.LIFT_SIGN * self.lift_tibia * lift
		)
		return offset

	def phase_obs(self) -> torch.Tensor:
		"""관측용 위상 (sin, cos) — (num_envs, 2)."""
		return torch.stack(
			[torch.sin(self.phase), torch.cos(self.phase)], dim=1)
