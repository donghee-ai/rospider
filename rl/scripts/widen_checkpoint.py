#!/usr/bin/env python3
"""체크포인트를 바뀐 태스크에 맞게 바꿔 이어 배운다 (ADR-0016, 실험-0028).

두 가지 변환. 둘 다 처음 행동이 바뀌기 전과 같도록 만든다(따뜻한 출발).

- ``--action_scale_ratio r``: 잔차 폭이 old → new로 바뀔 때 r = old/new. actor 마지막
  층의 weight·bias와 가우시안 std를 r배 — 출력 a가 r배가 되어 new·a = old·a_old.
- ``--insert_at i --insert_n n``: policy 관측 그룹에 점 n개가 i 자리에 더해질 때(앞 높이 지도).
  actor·critic 첫 층에 0 열을 끼우고(새 입력은 처음엔 무시) 정규화 통계에 평균 0·분산 1을
  끼운다. critic 관측은 [policy, critic] 순이라 같은 i 자리다.

optimizer 상태는 비운다(param_groups만 남김) — 학습·채점 스크립트의 load가 그대로 통과한다.

    python scripts/widen_checkpoint.py --src <model.pt> --dst <out.pt> \\
        --action_scale_ratio 0.5
    python scripts/widen_checkpoint.py --src <model.pt> --dst <out.pt> \\
        --insert_at 65 --insert_n 117
"""
import argparse
import pathlib

import torch


def insert_columns(
	tensor: torch.Tensor, at: int, n: int, fill: float,
) -> torch.Tensor:
	"""마지막 차원 at 자리에 fill 값 n열을 끼운다."""
	head, tail = tensor[..., :at], tensor[..., at:]
	pad = torch.full(
		(*tensor.shape[:-1], n), fill, dtype=tensor.dtype, device=tensor.device)
	return torch.cat([head, pad, tail], dim=-1)


def widen_obs(state: dict, at: int, n: int) -> None:
	"""첫 층·정규화 통계에 관측 n개를 at 자리에 끼운다 (제자리)."""
	for key, fill in (('obs_normalizer._mean', 0.0),
			('obs_normalizer._var', 1.0), ('obs_normalizer._std', 1.0)):
		if key in state:
			state[key] = insert_columns(state[key], at, n, fill)
	state['mlp.0.weight'] = insert_columns(state['mlp.0.weight'], at, n, 0.0)


def scale_action(state: dict, ratio: float) -> None:
	"""actor 마지막 층과 std를 ratio배 (제자리)."""
	last = max(
		int(k.split('.')[1]) for k in state if k.startswith('mlp.')
		and k.endswith('.weight'))
	state[f'mlp.{last}.weight'] = state[f'mlp.{last}.weight'] * ratio
	state[f'mlp.{last}.bias'] = state[f'mlp.{last}.bias'] * ratio
	if 'distribution.std_param' in state:
		state['distribution.std_param'] = \
			state['distribution.std_param'] * ratio


def main() -> None:
	"""변환해서 저장한다."""
	parser = argparse.ArgumentParser()
	parser.add_argument('--src', required=True)
	parser.add_argument('--dst', required=True)
	parser.add_argument('--action_scale_ratio', type=float, default=1.0)
	parser.add_argument('--insert_at', type=int, default=0)
	parser.add_argument('--insert_n', type=int, default=0)
	args = parser.parse_args()
	ck = torch.load(args.src, map_location='cpu', weights_only=False)
	actor, critic = ck['actor_state_dict'], ck['critic_state_dict']
	before = tuple(actor['mlp.0.weight'].shape)
	if args.action_scale_ratio != 1.0:
		scale_action(actor, args.action_scale_ratio)
	if args.insert_n > 0:
		widen_obs(actor, args.insert_at, args.insert_n)
		widen_obs(critic, args.insert_at, args.insert_n)
	# optimizer 상태는 모양이 달라지니 비운다 (param_groups는 남겨 rsl_rl load가 통과하게)
	optimizer = ck.get('optimizer_state_dict') or {}
	ck['optimizer_state_dict'] = {
		'state': {}, 'param_groups': optimizer.get('param_groups', [])}
	pathlib.Path(args.dst).parent.mkdir(parents=True, exist_ok=True)
	torch.save(ck, args.dst)
	print(f'actor 첫 층 {before} → {tuple(actor["mlp.0.weight"].shape)}, '
		f'critic 첫 층 {tuple(critic["mlp.0.weight"].shape)}, '
		f'행동 배율 {args.action_scale_ratio}, iter {ck.get("iter")} → {args.dst}')


if __name__ == '__main__':
	main()
