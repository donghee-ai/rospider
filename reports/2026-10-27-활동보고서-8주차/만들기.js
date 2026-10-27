// 8주차 활동 보고서 docx 생성 (5~7주차 만들기.js와 같은 양식). 실행: NODE_PATH=<docx 설치 경로> node 만들기.js
const fs = require('fs');
const {
	Document, Packer, Paragraph, TextRun, Table, TableRow, TableCell,
	WidthType, AlignmentType, VerticalAlign, BorderStyle, ShadingType,
	ImageRun, LevelFormat,
} = require('docx');

const FONT = '맑은 고딕';
const GRAY = 'F2F2F2';
const NAVY = '1F3864';
const W = 9638; // 17 cm
const COLS = [1700, 2300, 2300, 1300, 2038];
const noBorder = { style: BorderStyle.NONE, size: 0, color: 'FFFFFF' };
const NOB = { top: noBorder, bottom: noBorder, left: noBorder, right: noBorder,
	insideHorizontal: noBorder, insideVertical: noBorder };

const run = (t, o = {}) => new TextRun({ text: t, font: FONT, size: 20, ...o });
const para = (t, o = {}, ro = {}) => new Paragraph({
	alignment: AlignmentType.LEFT, spacing: { before: 40, after: 40 },
	children: [run(t, ro)], ...o });
const center = (t, ro = {}) => para(t, { alignment: AlignmentType.CENTER }, ro);
const bullet = (t) => new Paragraph({
	numbering: { reference: 'bul', level: 0 },
	spacing: { before: 20, after: 20 }, children: [run(t)] });
const head = (t) => new Paragraph({
	spacing: { before: 80, after: 20 }, children: [run(t, { bold: true })] });

const cell = (children, w, o = {}) => new TableCell({
	width: { size: w, type: WidthType.DXA },
	verticalAlign: VerticalAlign.CENTER,
	margins: { top: 60, bottom: 60, left: 100, right: 100 },
	children: Array.isArray(children) ? children : [children], ...o });
const label = (t, w, o = {}) => cell(
	t.split('\n').map((s) => center(s, { bold: true })), w,
	{ shading: { type: ShadingType.CLEAR, fill: GRAY, color: 'auto' }, ...o });
const span4 = (children, o = {}) => cell(children, COLS[1] + COLS[2] + COLS[3] + COLS[4],
	{ columnSpan: 4, ...o });

const img = (file, wpx, hpx) => new ImageRun({
	type: 'png', data: fs.readFileSync(file),
	transformation: { width: wpx, height: hpx } });
const photo = (file, caption, wpx, hpx) => cell([
	new Paragraph({ alignment: AlignmentType.CENTER, children: [img(file, wpx, hpx)] }),
	center(caption, { size: 16, color: '555555' }),
], 3869);

const P = (file, cap, w, h) => ({ file, cap, w, h });
const PH = {
	계단: P('사진1_계단.png', '계단 오르기 (Gazebo)', 150, 80),
	강화: P('사진2_강화학습단.png', '강화학습 보행 학습 화면 (Isaac Lab)', 142, 80),
	젠가: P('사진3_젠가.png', '젠가 블록 찾아 집어 쌓기 (Gazebo)', 220, 74),
	지도: P('사진4_지도비교.png', '지도 비교: Gazebo(왼쪽), Isaac Sim(오른쪽)', 184, 74),
};
const photoCell = (p) => cell([
	new Paragraph({ alignment: AlignmentType.CENTER, children: [img(p.file, p.w, p.h)] }),
	center(p.cap, { size: 16, color: '555555' }),
], 3869);
const photoGrid = (list) => {
	const rows = [];
	for (let i = 0; i < list.length; i += 2) {
		const pair = list.slice(i, i + 2);
		rows.push(new TableRow({ children: pair.length === 2
			? pair.map(photoCell)
			: [cell([
				new Paragraph({ alignment: AlignmentType.CENTER, children: [img(pair[0].file, pair[0].w * 1.5, pair[0].h * 1.5)] }),
				center(pair[0].cap, { size: 16, color: '555555' }),
			], 7738, { columnSpan: 2 })] }));
	}
	return new Table({ width: { size: 7738, type: WidthType.DXA }, columnWidths: [3869, 3869],
		borders: NOB, rows });
};

const members = [
	['2293085', '최명기'], ['2493080', '송하원'], ['2393089', '김동희'], ['2293074', '박지민'],
];
const memberRows = () => members.map((m, i) => new TableRow({ children: [
	cell(center(m[0]), COLS[1]), cell(center(m[1]), COLS[2]),
	...(i === 0 ? [label('협력기업', COLS[3], { rowSpan: 2 }), cell(center('로보시지'), COLS[4], { rowSpan: 2 })]
		: i === 2 ? [label('담당자', COLS[3], { rowSpan: 2 }), cell(center('윤성준 팀장'), COLS[4], { rowSpan: 2 })]
		: []),
] }));

const WEEKS = [
	{
		week: 8, date: '2026-10-27',
		now: [
			head('실물 로봇 없이 시뮬레이션(Gazebo, Isaac Sim)에서 기능 확인'),
			bullet('계단·경사 오르기: 공식 보행의 발 드는 높이를 20 mm에서 45 mm로 높여 30 mm 계단 3단과 15도 경사를 오름. 각각 한 번씩만 시험했고 오르면서 방향이 틀어지는 문제가 있음'),
			bullet('블록 집기: 바닥에 흩어 놓은 젠가 블록을 팔 끝 카메라로 찾고, 로봇이 스스로 추정한 위치를 기준으로 걸어가 집어서 쌓도록 구현함. 공식 팔 제어 코드로 블록 3개를 3층까지 쌓았고, 쌓은 위치 오차는 6~18 mm 정도였음'),
			bullet('지도 작성·길찾기: 같은 경로를 Gazebo와 Isaac Sim에서 걸으며 지도를 만들어 비교함. 정답 지도와 겹치는 비율이 Gazebo 64 %, Isaac Sim 98 %로 차이가 있어 원인을 확인 중이며, 목표 5곳 길찾기는 각각 5곳, 4곳 도착'),
			bullet('LLM 에이전트: OpenClaw 에이전트에 걷기, 장소 이동, 사진 촬영 등 기능 6개를 연결해 채팅으로 집 안을 둘러보는 11단계 시나리오를 진행함. 세 번째 시도에서 11단계를 모두 마쳤고, 스스로 계획을 세우는 부분은 작업 중'),
			bullet('강화학습 보행: Isaac Lab에서 낮은 단을 오르는 보행을 학습시키는 중이며, 아직 시험 단계임'),
		],
		next: [
			bullet('전체 진행 보고서 PDF 정리 및 제출'),
			bullet('블록 집기 반복 시험으로 성공률과 오차 확인'),
			bullet('강화학습 보행 학습 계속 진행'),
			bullet('LLM 에이전트가 기억해 둔 물건 위치로 찾아가는 기능 시험'),
		],
		photos: [PH.계단, PH.강화, PH.젠가, PH.지도],
	},
];

const build = (wk) => {
	const table = new Table({
		width: { size: W, type: WidthType.DXA }, columnWidths: COLS,
		rows: [
			new TableRow({ children: [label('제출일', COLS[0]),
				span4(center(wk.date, { bold: true }))] }),
			new TableRow({ children: [label('프로젝트명', COLS[0]),
				span4(para('Hiwonder ROSpider(6족 보행 로봇 + 6축 팔) 공식 자료 따라하기·한국어화·강의 영상 제작'))] }),
			new TableRow({ children: [
				label('팀\n구성원', COLS[0], { rowSpan: 5 }),
				label('학번', COLS[1]), label('이름', COLS[2]),
				label('협업 기업 및 담당자', COLS[3] + COLS[4], { columnSpan: 2 }),
			] }),
			...memberRows(),
			new TableRow({ children: [label('이번 주\n활동 내용', COLS[0]), span4(wk.now)] }),
			new TableRow({ children: [label('다음 주\n활동 계획', COLS[0]), span4(wk.next)] }),
			new TableRow({ children: [label('활동 사진\n(1장 이상)', COLS[0]), span4([photoGrid(wk.photos)])] }),
		],
	});
	return new Document({
		styles: { default: { document: { run: { font: FONT, size: 20 } } } },
		numbering: { config: [{ reference: 'bul', levels: [{
			level: 0, format: LevelFormat.BULLET, text: '•', alignment: AlignmentType.LEFT,
			style: { paragraph: { indent: { left: 360, hanging: 240 } } } }] }] },
		sections: [{
			properties: { page: { margin: { top: 1134, bottom: 1134, left: 1134, right: 1134 } } },
			children: [
				new Paragraph({ children: [img('로고.png', 130, 26)], spacing: { after: 120 } }),
				new Paragraph({
					alignment: AlignmentType.CENTER, spacing: { before: 60, after: 200 },
					border: { top: { style: BorderStyle.SINGLE, size: 12, color: NAVY, space: 4 },
						bottom: { style: BorderStyle.SINGLE, size: 12, color: NAVY, space: 4 } },
					children: [run(`기업연계 AI캡스톤디자인 ${wk.week}주차 활동 보고서`, { bold: true, size: 32 })],
				}),
				table,
				para('※ 기업체 관계자 혹은 자체 온라인/오프라인 회의시 회의 사진 혹은 개발 사진을 첨부하기 바랍니다.',
					{ spacing: { before: 80 } }, { size: 16 }),
			],
		}],
	});
};

(async () => {
	for (const wk of WEEKS) {
		const b = await Packer.toBuffer(build(wk));
		fs.writeFileSync(`기업연계 AI캡스톤디자인 활동보고서_${wk.week}주차_ROSpider.docx`, b);
		console.log('ok', wk.week);
	}
})();
