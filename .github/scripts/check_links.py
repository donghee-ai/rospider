#!/usr/bin/env python3
"""마크다운 문서의 상대 링크가 실제 파일을 가리키는지 본다.

폴더를 옮기거나 이름을 바꾸면 링크가 조용히 깨진다. check_graph.py는
front matter의 id·related만 보므로 본문 링크는 여기서 따로 본다.
**git이 추적하는 파일**을 가리켜야 통과한다 — 디스크에만 있는 파일로 가는 링크는
GitHub에서 깨지기 때문이다. 예외는 로컬 전용으로 정한 `결정기록/`(.gitignore)뿐이다.
외부 URL(http…)과 앵커만 있는 링크(#…)는 보지 않는다.

사용법:
	python3 .github/scripts/check_links.py
"""
import pathlib
import re
import subprocess
import sys
import urllib.parse
from typing import Final

ROOT: Final[pathlib.Path] = pathlib.Path(__file__).resolve().parents[2]
# [글자](대상) 또는 [글자](대상 "제목")
LINK: Final = re.compile(r'\[[^\]]*\]\(([^)\s]+)(?:\s+"[^"]*")?\)')
CODE_FENCE: Final[str] = '```'
# 저장소에 올리지 않는 로컬 전용 폴더 (링크는 로컬에서만 열린다)
LOCAL_ONLY: Final[tuple[str, ...]] = ('결정기록',)


def tracked_files() -> set[pathlib.Path]:
	"""git이 추적하는 파일과 그 상위 폴더 전부."""
	out = subprocess.run(['git', '-c', 'core.quotepath=off', 'ls-files'],
		cwd=ROOT, capture_output=True, text=True, check=True).stdout
	paths = set()
	for line in out.splitlines():
		path = ROOT / line
		paths.add(path)
		paths.update(path.parents)
	return paths


def is_link_ok(target: pathlib.Path, tracked: set[pathlib.Path]) -> bool:
	"""추적 중인 파일·폴더이거나 로컬 전용 폴더 안이면 통과."""
	try:
		parts = target.relative_to(ROOT).parts
	except ValueError:
		return False  # 저장소 밖
	if parts and parts[0] in LOCAL_ONLY:
		return True
	return target in tracked


def broken_links(path: pathlib.Path, tracked: set[pathlib.Path]) -> list[str]:
	"""파일 하나에서 깨진 상대 링크를 찾는다.

	Args:
		path: 검사할 마크다운 파일.
		tracked: git이 추적하는 파일·폴더.

	Returns:
		`경로:줄: 링크` 형식의 목록.
	"""
	problems = []
	is_in_code = False
	lines = path.read_text(encoding='utf-8').splitlines()
	for number, line in enumerate(lines, start=1):
		if line.lstrip().startswith(CODE_FENCE):
			is_in_code = not is_in_code
			continue
		if is_in_code:
			continue
		for target in LINK.findall(line):
			if target.startswith(('http://', 'https://', 'mailto:', '#')):
				continue
			file_part = urllib.parse.unquote(target.split('#', 1)[0])
			if not file_part:
				continue
			target_path = (path.parent / file_part).resolve()
			if not is_link_ok(target_path, tracked):
				name = path.relative_to(ROOT)
				problems.append(f'{name}:{number}: {target}')
	return problems


def main() -> int:
	"""검사를 돌리고, 깨진 링크가 있으면 1을 돌려준다."""
	tracked = tracked_files()
	files = sorted(p for p in tracked if p.suffix == '.md' and p.is_file())
	problems = [p for path in files for p in broken_links(path, tracked)]
	for problem in problems:
		print(problem)
	print(f'문서 {len(files)}개, 깨진 링크 {len(problems)}개')
	return 1 if problems else 0


if __name__ == '__main__':
	sys.exit(main())
