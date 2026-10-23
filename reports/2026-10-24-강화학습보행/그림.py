"""그림2: 지형별 채점 막대 — 사전 보행만 vs 험지 정책 (전진 거리 %, 넘어짐 %)."""
import matplotlib
import matplotlib.pyplot as plt

matplotlib.rcParams['font.family'] = 'Noto Sans CJK JP'
matplotlib.rcParams['axes.unicode_minus'] = False

TERRAINS = ['계단', '역계단', '상자', '요철', '경사', '역경사']
# 19 s, 명령 0.2 m/s (3.8 m) 대비 전진 %, 넘어짐 % — 실험-0028 표
PRIOR_FALL = [100, 100, 100, 100, 100, 100]
R8_FWD, R8_FALL = [29, 37, 31, 31, 43, 40], [21, 32, 45, 45, 23, 21]
R9_FWD, R9_FALL = [27, 40, 35, 27, 50, 35], [12, 19, 46, 43, 22, 18]


def main() -> None:
	"""두 판을 그린다."""
	fig, axes = plt.subplots(1, 2, figsize=(11, 3.8))
	x = range(len(TERRAINS))
	w = 0.27
	axes[0].bar([i - w for i in x], [1] * 6, w, label='사전 보행만 (≈0 %)', color='#bbbbbb')
	axes[0].bar(list(x), R8_FWD, w, label='험지 정책 r8', color='#ff7f0e')
	axes[0].bar([i + w for i in x], R9_FWD, w, label='험지 정책 r9', color='#2ca02c')
	axes[0].set_title('19초 동안 전진 거리 (명령 3.8 m 대비 %)')
	axes[1].bar([i - w for i in x], PRIOR_FALL, w, label='사전 보행만', color='#bbbbbb')
	axes[1].bar(list(x), R8_FALL, w, label='험지 정책 r8', color='#ff7f0e')
	axes[1].bar([i + w for i in x], R9_FALL, w, label='험지 정책 r9', color='#2ca02c')
	axes[1].set_title('19초 안에 넘어진 비율 (%)')
	for ax in axes:
		ax.set_xticks(list(x))
		ax.set_xticklabels(TERRAINS)
		ax.grid(axis='y', alpha=0.3)
		ax.legend(fontsize=8)
	fig.tight_layout()
	fig.savefig('그림2_지형채점.png', dpi=130)
	print('saved')


if __name__ == '__main__':
	main()
