#!/usr/bin/env python3
"""문서 그래프 검증: front matter, id 중복, related 참조, 폴더 README."""
import sys, pathlib, re

ROOT = pathlib.Path(__file__).resolve().parents[2]
SKIP_DIRS = {'.git', 'for_me.md', '개인메모.md', 'docs/decisions', 'ws/src/rf2o_laser_odometry', 'ws/build', 'ws/install', 'ws/log', 'ws/hiwonder_rospider', 'reference/snapshots', 'node_modules'}
REQUIRED = ['id', 'title', 'type', 'status', 'updated']
TYPES = {'index','design','decision','issue','postmortem','guide','reference','log','package'}
STATUS = {'draft','active','blocked','resolved','superseded','archived'}

errors, warnings = [], []

def parse_fm(text):
    if not text.startswith('---\n'):
        return None
    end = text.find('\n---', 4)
    if end == -1:
        return None
    fm = {}
    for line in text[4:end].splitlines():
        if ':' not in line:
            continue
        k, v = line.split(':', 1)
        v = v.strip()
        if v.startswith('[') and v.endswith(']'):
            v = [x.strip() for x in v[1:-1].split(',') if x.strip()]
        fm[k.strip()] = v
    return fm

def skip(p):
    rel = str(p.relative_to(ROOT))
    return any(rel.startswith(d) for d in SKIP_DIRS)

docs, ids = {}, {}
for p in sorted(ROOT.rglob('*.md')):
    if skip(p):
        continue
    rel = p.relative_to(ROOT)
    fm = parse_fm(p.read_text(encoding='utf-8'))
    if fm is None:
        errors.append(f"{rel}: front matter 없음")
        continue
    for k in REQUIRED:
        if k not in fm:
            errors.append(f"{rel}: 필수 필드 '{k}' 없음")
    t, s = fm.get('type'), fm.get('status')
    if t and t not in TYPES:
        errors.append(f"{rel}: 알 수 없는 type '{t}'")
    if s and s not in STATUS:
        errors.append(f"{rel}: 알 수 없는 status '{s}'")
    if not re.match(r'^\d{4}-\d{2}-\d{2}$', str(fm.get('updated', ''))):
        errors.append(f"{rel}: updated는 YYYY-MM-DD 형식")
    i = fm.get('id')
    if i:
        if i in ids:
            errors.append(f"{rel}: id '{i}' 중복 (이미 {ids[i]})")
        else:
            ids[i] = rel
    docs[rel] = fm

for rel, fm in docs.items():
    for r in fm.get('related', []) or []:
        # ADR은 저장소에 올리지 않는다(로컬 보관). 참조는 허용하고 존재 검사는 건너뛴다
        if r.startswith('adr-'):
            continue
        if r not in ids:
            errors.append(f"{rel}: related '{r}' 를 찾을 수 없음")

for d in sorted({p.parent for p in docs}):
    if str(d) == '.' or str(d).startswith('.github'):
        continue
    if not (ROOT / d / 'README.md').exists():
        errors.append(f"{d}/: README.md 없음 (폴더 진입점 필수)")

linked = {r for fm in docs.values() for r in (fm.get('related') or [])}
for i, rel in ids.items():
    if i not in linked and docs[rel].get('type') != 'index':
        warnings.append(f"{rel}: 어떤 문서도 '{i}' 를 참조하지 않음 (고아 노드)")

for w in warnings:
    print(f"::warning::{w}")
for e in errors:
    print(f"::error::{e}")

print(f"\n문서 {len(docs)}개, id {len(ids)}개, 오류 {len(errors)}개, 경고 {len(warnings)}개")
sys.exit(1 if errors else 0)
