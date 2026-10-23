#!/usr/bin/env python3
"""문서 그래프 검증: front matter, id 중복, related 참조, 폴더 README."""
import pathlib
import re
import sys
from typing import Final

ROOT: Final[pathlib.Path] = pathlib.Path(__file__).resolve().parents[2]
SKIP_DIRS: Final[set[str]] = {
	'.git',
	'for_me.md',
	'개인메모.md',
	'ws/src/rf2o_laser_odometry',
	'ws/build',
	'ws/install',
	'ws/log',
	'ws/hiwonder_rospider',
	'ws_official/src/hiwonder',  # 공식 src/ 사본 (gitignore)
	'ws_official/build',
	'ws_official/install',
	'ws_official/log',
	'ws/.gz_cache',  # 받아 둔 외부 월드 모델 (gitignore)
	'docs/3-사실과출처/snapshots',
	'node_modules',
	'physical_class',  # 수업 과제 — 그래프 밖, 진입점은 그 폴더 README.md
	'dist',  # 팀 공유용 배포판 사본 (tools/make_release.sh) — 같은 id의 복사본이라 그래프 밖
	'tools/release',  # 배포판에 들어가는 README·스크립트 — 배포판 안에서만 읽힌다
	'reports',  # 보고 원고 (노션용) — 그래프 밖
	'ws_official/src/external',  # 소스로 빌드하는 외부 패키지 (gitignore)
	# OpenClaw SKILL.md — 그 도구의 front matter 형식
	'ws_official/src/rospider_openclaw/skills',
	# OpenClaw 에이전트 규칙 (AGENTS.md)
	'ws_official/src/rospider_openclaw/workspace',
}
REQUIRED: Final[list[str]] = ['id', 'title', 'type', 'status', 'updated']
TYPES: Final[set[str]] = {
	'index',
	'design',
	'decision',
	'issue',
	'postmortem',
	'guide',
	'reference',
	'log',
	'package',
}
STATUS: Final[set[str]] = {
	'draft',
	'active',
	'blocked',
	'resolved',
	'superseded',
	'archived',
}

FrontMatter = dict[str, str | list[str]]


def parse_front_matter(text: str) -> FrontMatter | None:
	"""문서 맨 앞의 `---` 블록을 키-값으로 읽는다.

	`[a, b]` 모양의 값은 목록으로 푼다.

	Args:
	    text: 문서 전체 내용.

	Returns:
	    키 → 값(문자열 또는 문자열 목록). front matter가 없으면 None.
	"""
	if not text.startswith('---\n'):
		return None
	end = text.find('\n---', 4)
	if end == -1:
		return None
	front_matter: FrontMatter = {}
	for line in text[4:end].splitlines():
		if ':' not in line:
			continue
		key, value = line.split(':', 1)
		value = value.strip()
		if value.startswith('[') and value.endswith(']'):
			value = [
				item.strip() for item in value[1:-1].split(',') if item.strip()
			]
		front_matter[key.strip()] = value
	return front_matter


def is_skipped(path: pathlib.Path) -> bool:
	"""검사에서 빼는 경로인지 본다.

	Args:
	    path: 저장소 안의 파일 경로.

	Returns:
	    SKIP_DIRS 중 하나로 시작하면 True.
	"""
	rel = str(path.relative_to(ROOT))
	return any(rel.startswith(skip_dir) for skip_dir in SKIP_DIRS)


def main() -> int:
	"""모든 문서를 검사해 경고·오류를 찍는다.

	Returns:
	    오류가 있으면 1, 없으면 0.
	"""
	errors: list[str] = []
	warnings: list[str] = []
	docs: dict[pathlib.Path, FrontMatter] = {}
	ids: dict[str, pathlib.Path] = {}

	for path in sorted(ROOT.rglob('*.md')):
		if is_skipped(path):
			continue
		rel = path.relative_to(ROOT)
		front_matter = parse_front_matter(path.read_text(encoding='utf-8'))
		if front_matter is None:
			errors.append(f'{rel}: front matter 없음')
			continue
		for key in REQUIRED:
			if key not in front_matter:
				errors.append(f'{rel}: 필수 필드 \'{key}\' 없음')
		doc_type = front_matter.get('type')
		status = front_matter.get('status')
		if doc_type and doc_type not in TYPES:
			errors.append(f'{rel}: 알 수 없는 type \'{doc_type}\'')
		if status and status not in STATUS:
			errors.append(f'{rel}: 알 수 없는 status \'{status}\'')
		updated = str(front_matter.get('updated', ''))
		if not re.match(r'^\d{4}-\d{2}-\d{2}$', updated):
			errors.append(f'{rel}: updated는 YYYY-MM-DD 형식')
		doc_id = front_matter.get('id')
		if doc_id:
			if doc_id in ids:
				errors.append(f'{rel}: id \'{doc_id}\' 중복 (이미 {ids[doc_id]})')
			else:
				ids[doc_id] = rel
		docs[rel] = front_matter

	for rel, front_matter in docs.items():
		for ref in front_matter.get('related', []) or []:
			# ADR은 저장소에 올리지 않는다(로컬 보관). 참조는 허용하고 존재
			# 검사는 건너뛴다
			if ref.startswith('adr-'):
				continue
			if ref not in ids:
				errors.append(f'{rel}: related \'{ref}\' 를 찾을 수 없음')

	for folder in sorted({rel.parent for rel in docs}):
		if str(folder) == '.' or str(folder).startswith('.github'):
			continue
		if not (ROOT / folder / 'README.md').exists():
			errors.append(f'{folder}/: README.md 없음 (폴더 진입점 필수)')

	linked = {
		ref for front_matter in docs.values()
		for ref in (front_matter.get('related') or [])
	}
	for doc_id, rel in ids.items():
		if doc_id not in linked and docs[rel].get('type') != 'index':
			warnings.append(f'{rel}: 어떤 문서도 \'{doc_id}\' 를 참조하지 않음 (고아 노드)')

	for warning in warnings:
		print(f'::warning::{warning}')
	for error in errors:
		print(f'::error::{error}')

	print(
		f'\n문서 {len(docs)}개, id {len(ids)}개, '
		f'오류 {len(errors)}개, 경고 {len(warnings)}개'
	)
	return 1 if errors else 0


if __name__ == '__main__':
	sys.exit(main())
