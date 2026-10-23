#!/usr/bin/env python3
"""보고.md → 보고.pdf (운영진 제출용, 2~3쪽).

마크다운 부분집합(제목·문단·글머리·표·그림)을 HTML로 바꾸고 weasyprint로 PDF를 만든다.
외부 마크다운 라이브러리 없이 돌리려고 직접 바꾼다.

    ~/.cache/claude-venv/bin/python reports/2026-10-24-중간전체보고/만들기.py
"""
import html
import pathlib
import re

HERE = pathlib.Path(__file__).resolve().parent
SRC = HERE / '보고.md'
OUT = HERE / '보고.pdf'
CSS = '''
@page { size: A4; margin: 18mm 16mm 16mm 16mm;
	@bottom-center { content: counter(page) " / " counter(pages);
		font-size: 9pt; color: #777; } }
body { font-family: "Noto Sans CJK KR", "Noto Sans CJK JP", sans-serif;
	font-size: 10pt; line-height: 1.55; color: #222; }
h1 { font-size: 19pt; margin: 0 0 2pt; }
p.meta { color: #666; font-size: 9pt; margin: 0 0 12pt; }
h2 { font-size: 13pt; margin: 14pt 0 5pt; padding-left: 7pt;
	border-left: 4px solid #1f5fa8; }
h3 { font-size: 10.5pt; margin: 9pt 0 3pt; }
p { margin: 3pt 0; text-align: justify; }
ul { margin: 2pt 0 4pt; padding-left: 16pt; } li { margin: 1.5pt 0; }
ol { margin: 2pt 0 4pt; padding-left: 18pt; }
table { border-collapse: collapse; width: 100%; margin: 5pt 0 6pt;
	font-size: 9pt; }
th, td { border: 1px solid #bbb; padding: 3pt 5pt; vertical-align: top; }
th { background: #f0f3f8; font-weight: 600; }
img { width: 100%; margin: 5pt 0 1pt; }
p.caption { font-size: 8.5pt; color: #555; margin: 0 0 7pt; text-align: left; }
strong { color: #111; }
'''


def inline(text: str) -> str:
	"""굵게·코드·링크만."""
	text = html.escape(text, quote=False)
	text = re.sub(r'\*\*(.+?)\*\*', r'<strong>\1</strong>', text)
	text = re.sub(r'`(.+?)`', r'<code>\1</code>', text)
	return text


def table(rows: list[str]) -> str:
	"""| a | b | 줄들 → <table>."""
	cells = [[c.strip() for c in r.strip().strip('|').split('|')] for r in rows]
	head, body = cells[0], [c for c in cells[2:]]
	out = ['<table><tr>' + ''.join(
		f'<th>{inline(c)}</th>' for c in head) + '</tr>']
	for r in body:
		out.append(
			'<tr>' + ''.join(f'<td>{inline(c)}</td>' for c in r) + '</tr>')
	return '\n'.join(out) + '</table>'


def convert(md: str) -> str:
	"""마크다운 부분집합 → HTML 본문."""
	lines = md.splitlines()
	out: list[str] = []
	i = 0
	first_para = True
	while i < len(lines):
		line = lines[i]
		if line.startswith('# '):
			out.append(f'<h1>{inline(line[2:])}</h1>')
		elif line.startswith('## '):
			out.append(f'<h2>{inline(line[3:])}</h2>')
		elif line.startswith('### '):
			out.append(f'<h3>{inline(line[4:])}</h3>')
		elif line.startswith('|'):
			rows = []
			while i < len(lines) and lines[i].startswith('|'):
				rows.append(lines[i])
				i += 1
			out.append(table(rows))
			continue
		elif line.startswith('- '):
			items = []
			while i < len(lines) and lines[i].startswith('- '):
				items.append(f'<li>{inline(lines[i][2:])}</li>')
				i += 1
			out.append('<ul>' + ''.join(items) + '</ul>')
			continue
		elif re.match(r'^\d+\. ', line):
			items = []
			while i < len(lines) and re.match(r'^\d+\. ', lines[i]):
				text = re.sub(r'^\d+\. ', '', lines[i])
				items.append(f'<li>{inline(text)}</li>')
				i += 1
			out.append('<ol>' + ''.join(items) + '</ol>')
			continue
		elif line.startswith('!['):
			m = re.match(r'!\[(.*?)\]\((.*?)\)', line)
			out.append(
				f'<img src="{m.group(2)}" alt="{html.escape(m.group(1))}">')
		elif line.startswith('그림 ') and '.' in line[:6]:
			out.append(f'<p class="caption">{inline(line)}</p>')
		elif line.strip():
			cls = ' class="meta"' if first_para else ''
			out.append(f'<p{cls}>{inline(line)}</p>')
			first_para = False
		i += 1
	return '\n'.join(out)


def main() -> None:
	"""PDF를 만든다."""
	from weasyprint import HTML
	body = convert(SRC.read_text(encoding='utf-8'))
	page = (
		'<!doctype html><html lang="ko"><head><meta charset="utf-8">'
		f'<style>{CSS}</style></head><body>{body}</body></html>'
	)
	(HERE / '보고.html').write_text(page, encoding='utf-8')
	HTML(string=page, base_url=str(HERE)).write_pdf(str(OUT))
	print(OUT)


if __name__ == '__main__':
	main()
