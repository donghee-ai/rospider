#!/usr/bin/env python3
"""말 대신 글 — 공식 음성 노드(vocal_detect)에 "들은 말"을 넣는다.

	python3 say.py "walk forward two steps and turn left"
	python3 say.py --wait "what do you see"   # 답(out/last_reply.txt)을 기다려 찍는다
	python3 say.py --log                          # 지금까지의 답(out/tts.log)

폴더는 llm.yaml의 voice.dir. 마이크 대역(speech.awake)이 in/의 파일을
깨움으로 치고, ASR 대역이 그 글을 공식 노드에 넘긴다.
"""
import argparse
import pathlib
import sys
import time

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from speech import _backend  # noqa: E402


def main() -> int:
	"""명령행."""
	parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
	parser.add_argument('text', nargs='*', help='들려줄 말')
	parser.add_argument('--wait', type=float, nargs='?', const=90.0,
		help='답이 올 때까지 기다린다 (초, 기본 90)')
	parser.add_argument('--log', action='store_true', help='답 기록 출력')
	args = parser.parse_args()
	root = _backend.voice_dir()
	reply = root / 'out' / 'last_reply.txt'
	if args.log:
		log = root / 'out' / 'tts.log'
		print(log.read_text(encoding='utf-8') if log.is_file() else '(없음)')
		return 0
	text = ' '.join(args.text).strip()
	if not text:
		parser.error('말을 적어야 한다')
	before = reply.stat().st_mtime if reply.is_file() else 0.0
	path = root / 'in' / f'{time.time():.3f}.txt'
	path.write_text(text, encoding='utf-8')
	print(f'→ {text}')
	if args.wait is None:
		return 0
	deadline = time.monotonic() + args.wait
	while time.monotonic() < deadline:
		if reply.is_file() and reply.stat().st_mtime > before:
			print(f'← {reply.read_text(encoding="utf-8")}')
			return 0
		time.sleep(0.2)
	print('(답 없음)', file=sys.stderr)
	return 1


if __name__ == '__main__':
	sys.exit(main())
