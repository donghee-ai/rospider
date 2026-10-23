#!/usr/bin/env python3
"""우리 Python 코드가 RobosEasy 규칙(규칙.md 3부)을 지키는지 본다.

검사하는 것은 포매터가 못 잡는 것들이다 (규칙.md 3부).

- 들여쓰기가 탭뿐인가 (공백 들여쓰기·혼용 금지)
- 한 줄이 80칸 안인가 (탭 = 4칸). URL이 든 줄은 봐준다
- 모듈·클래스 수준 공개 함수에 docstring이 있는가
- 그 함수들의 인자·반환에 타입 힌트가 있는가 (줄에 `noqa: ANN`이면 봐준다)
- `bool` 인자 이름이 `is_`·`has_`로 시작하는가

외부 저장소(ws/hiwonder_rospider 등)는 git이 추적하지 않으므로 대상이 아니다.

사용법:
	python3 .github/scripts/check_style.py          # 추적 중인 .py 전부
	python3 .github/scripts/check_style.py a.py b.py
"""
import ast
import io
import pathlib
import subprocess
import sys
import tokenize
from typing import Final

ROOT: Final[pathlib.Path] = pathlib.Path(__file__).resolve().parents[2]
COLUMN_LIMIT: Final[int] = 80
TAB_WIDTH: Final[int] = 4


def tracked_python_files() -> list[pathlib.Path]:
	"""git이 추적하는 .py 파일 목록을 돌려준다.

	physical_class/(수업 과제)는 뺀다. 학부 과제라 타입 힌트·docstring 없이
	쉽게 쓰기로 했다 — 탭·80자는 지킨다.
	"""
	out = subprocess.run(
		['git', '-c', 'core.quotepath=off', 'ls-files', '*.py',
			':!physical_class'],
		cwd=ROOT,
		capture_output=True,
		text=True,
		check=True
	).stdout
	return [ROOT / line for line in out.splitlines() if line]


def string_body_lines(source: str) -> set[int]:
	"""여러 줄 문자열의 둘째 줄부터 끝 줄까지의 줄 번호를 돌려준다.

	그 줄들의 앞 공백은 문자열 내용이라 들여쓰기 검사에서 뺀다.

	Args:
		source: 파일 내용.

	Returns:
		1부터 세는 줄 번호 집합.
	"""
	lines: set[int] = set()
	tokens = tokenize.generate_tokens(io.StringIO(source).readline)
	try:
		for token in tokens:
			if token.type == tokenize.STRING and token.end[0] > token.start[0]:
				lines.update(range(token.start[0] + 1, token.end[0] + 1))
	except (tokenize.TokenError, SyntaxError):
		pass  # 문법이 깨진 파일은 거기까지만 본다. 파이썬 자체가 따로 잡는다
	return lines


def check_functions(source: str, name: object) -> list[str]:
	"""모듈·클래스 수준 함수의 docstring·타입 힌트·bool 이름을 본다.

	Args:
		source: 파일 내용.
		name: 문제 줄 앞에 붙일 파일 이름.

	Returns:
		`경로:줄: 내용` 형식의 문제 목록.
	"""
	try:
		tree = ast.parse(source)
	except SyntaxError:
		return []  # 문법 오류는 파이썬 자체가 잡는다
	lines = source.splitlines()
	problems = []
	classes = [n for n in ast.walk(tree) if isinstance(n, ast.ClassDef)]
	scopes = [tree, *classes]
	for scope in scopes:
		for node in scope.body:
			if not isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
				continue
			where = f'{name}:{node.lineno}: {node.name}'
			is_public = not node.name.startswith('_')
			if is_public and ast.get_docstring(node) is None:
				problems.append(f'{where} docstring이 없다')
			arguments = node.args.args + node.args.kwonlyargs
			if 'noqa: ANN' not in lines[node.lineno - 1]:
				if node.returns is None and node.name != '__init__':
					problems.append(f'{where} 반환 타입 힌트가 없다')
				problems += [
					f'{where} 인자 {a.arg}에 타입 힌트가 없다' for a in arguments
					if a.arg not in ('self', 'cls') and a.annotation is None
				]
			problems += [
				f'{where} bool 인자 {a.arg}는 is_·has_로 시작해야 한다'
				for a in arguments
				if isinstance(a.annotation, ast.Name)
				and a.annotation.id == 'bool'
				and not a.arg.startswith(('is_', 'has_'))
			]
	return problems


def check_file(path: pathlib.Path) -> list[str]:
	"""파일 하나를 검사해 문제 목록을 돌려준다.

	Args:
		path: 검사할 .py 파일.

	Returns:
		`경로:줄: 내용` 형식의 문제 목록. 문제가 없으면 빈 목록.
	"""
	source = path.read_text(encoding='utf-8')
	skip_indent = string_body_lines(source)
	name = path.relative_to(ROOT) if path.is_relative_to(ROOT) else path
	problems = []
	for number, line in enumerate(source.splitlines(), start=1):
		indent = line[:len(line) - len(line.lstrip(' \t'))]
		if number not in skip_indent and line.strip() and ' ' in indent:
			problems.append(f'{name}:{number}: 들여쓰기에 공백이 있다 (탭만 쓴다)')
		width = len(line.expandtabs(TAB_WIDTH))
		if width > COLUMN_LIMIT and 'http' not in line:
			problems.append(f'{name}:{number}: {width}칸 (최대 {COLUMN_LIMIT})')
	return problems + check_functions(source, name)


def selftest() -> None:
	"""검사 규칙이 깨지지 않았는지 확인한다."""
	import tempfile
	sample = (
		'def f() -> None:\n'
		'\t"""문서.\n\n    공백으로 들여쓴 문서 줄은 봐준다.\n\t"""\n'
		'\tx = "' + 'a' * 80 + '"\n'
		'def g() -> None:\n'
		'    y = 2\n'
	)
	with tempfile.NamedTemporaryFile('w', suffix='.py', delete=False) as file:
		file.write(sample)
	problems = check_file(pathlib.Path(file.name))
	problems = [p for p in problems if '칸' in p or '공백' in p]
	assert len(problems) == 2, problems
	functions = check_functions(
		'def good(is_on: bool) -> int:\n\t"""문서."""\n\treturn 1\n'
		'def bad(flag: bool, x):\n\treturn x\n', 'f.py'
	)
	assert len(functions) == 4, functions  # docstring·반환·x 힌트·flag 이름
	assert ':6:' in problems[0] and '칸' in problems[0], problems
	assert ':8:' in problems[1] and '공백' in problems[1], problems
	print('selftest OK')


def main(argv: list[str]) -> int:
	"""검사를 돌리고, 문제가 있으면 1을 돌려준다."""
	if argv == ['--selftest']:
		selftest()
		return 0
	files = [pathlib.Path(arg).resolve() for arg in argv]
	files = files or tracked_python_files()
	problems = [p for path in files for p in check_file(path)]
	for problem in problems:
		print(problem)
	print(f'파일 {len(files)}개, 문제 {len(problems)}개')
	return 1 if problems else 0


if __name__ == '__main__':
	sys.exit(main(sys.argv[1:]))
