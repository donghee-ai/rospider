// 5·6·7주차 활동 보고서 docx 생성. 실행: NODE_PATH=<docx 설치 경로> node 만들기.js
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
	구조: P('사진1_구조.png', '공식 25패키지 그대로 + 가상 하드웨어 3개로 구성한 개발 환경 (Gazebo Fortress)', 250, 104),
	로봇: P('사진2_가제보로봇.png', 'Gazebo에 띄운 ROSpider (6족 + 팔) — TB3 House 월드', 250, 134),
	화면: P('사진3_가제보RViz.png', 'Gazebo + RViz (로봇 모델·지도·LaserScan·카메라·slam_toolbox)', 250, 134),
	지도: P('사진4_SLAM지도.png', 'SLAM 결과: 공식 설정 그대로(왼쪽) vs 다리 오도메트리 덧씌우기(오른쪽)', 250, 116),
	라이다: P('사진5_라이다.png', 'RViz에서 본 라이다 스캔(주황 점)과 로봇 — SLAM 입력', 250, 130),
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
		week: 5, date: '2026-10-06',
		now: [
			head('개발 환경 세팅 (실기체 도착 전, 로봇 없이 할 수 있는 준비)'),
			bullet('실기체·공식 위키와 같은 배포판(Ubuntu 22.04 + ROS 2 Humble + Gazebo Fortress)으로 Docker 개발 컨테이너를 구축. 워크스페이스 호스트 마운트, GPU·X11 설정, 빌드·실행 스크립트(run.sh) 정리'),
			bullet('Hiwonder 공식 저장소(ROSpider)를 내려받아 패키지 25개의 이름·경로·URDF를 실물로 확인. 공식 노드를 x86 PC에서 빌드(음성 모듈 1개만 arm64 라이브러리라 제외)'),
			bullet('하드웨어 드라이버 3개(제어 보드·LD19 라이다·Aurora 깊이카메라)만 시뮬용 가상 하드웨어로 대체하는 구조 설계 — 실기체가 오면 이 3개만 실제 드라이버로 바꾸면 됨'),
			bullet('ARM64 전용 공식 보행 역기구학(kinematics.so)을 QEMU ARM64 컨테이너에서 띄워 x86에서도 호출(초당 약 18,600회)'),
			bullet('환경 구축·실행 절차를 SETUP.md / SIMULATION.md(한·영)로 문서화, 막힌 문제는 이슈로 기록. 팀 코드 컨벤션(브랜치·커밋 태그·Python 스타일)과 문서 검사 스크립트 적용'),
		],
		next: [
			bullet('공식 URDF(6족 + 팔)에 센서·제어기 플러그인을 더해 Gazebo에 로봇 띄우기'),
			bullet('공식 보행 코드로 평지 직진·회전 확인, 키보드 조종 노드 작성'),
			bullet('라이다·IMU·카메라를 실기체 사양으로 맞추고 RViz에서 확인'),
		],
		photos: [PH.구조],
	},
	{
		week: 6, date: '2026-10-13',
		now: [
			head('시뮬레이션(Gazebo)에 ROSpider 띄워보기'),
			bullet('공식 URDF(6족 18DOF + 팔 6DOF, 관절 29개)에 센서·제어기 플러그인을 더한 시뮬 URDF로 Gazebo에 스폰. 충돌 형상 단순화로 실시간 계수 0.99 확보'),
			bullet('공식 보행 코드(삼각보행)로 평지 직진·회전 확인, WASD 키보드 조종 노드로 걷기. 공식 앱 기능(장애물 피하기·물체 따라가기)도 가상 로봇에서 동작'),
			bullet('센서를 실기체 사양(라이다 10 Hz·IMU 50 Hz·깊이카메라)에 맞추고 RViz에서 로봇 모델·LaserScan·카메라 영상 확인'),
			bullet('공식 상태 추정 체인(보드 IMU → imu_calib → madgwick, 라이다 → laser_filters → rf2o → EKF /odom)이 가상 하드웨어 위에서 공식 주기대로 도는 것 확인'),
			bullet('초기에 MuJoCo·Isaac Sim도 올려 비교(세 시뮬 관절 일치), 본 작업 환경은 Gazebo로 확정. 공식 자료의 문제점(다리 방향 설정 불일치 등) 기록'),
		],
		next: [
			bullet('공식 센서 체인 위에 slam_toolbox를 붙여 ROS 구조 그대로 SLAM 진행'),
			bullet('TB3 House 월드를 같은 경로로 돌며 지도 작성, 정답 지도와 비교하는 평가 도구 작성'),
			bullet('공식 설정 그대로와 다리 오도메트리 보완을 같은 조건으로 공정 비교, Nav2 길찾기 시험'),
		],
		photos: [PH.로봇, PH.화면],
	},
	{
		week: 7, date: '2026-10-20',
		now: [
			head('ROS 구조에 맞게 SLAM 진행'),
			bullet('공식 센서 처리 체인을 그대로 구성: 보드 IMU → imu_calib → madgwick(/imu), 라이다 → laser_filters(/scan) → rf2o 레이저 오도메트리 → EKF(/odom) → TF → slam_toolbox'),
			bullet('TB3 House 월드(15 × 10.5 m)를 같은 경로(약 60 m)로 돌며 지도를 그리고, 정답 지도와 10 cm 기준 정밀도·재현율로 채점하는 평가 도구를 만들어 공정 비교'),
			bullet('공식 설정 그대로는 걷는 동안 몸이 흔들려 레이저 오도메트리가 무너짐(지도 정밀도 약 16 %, Nav2 목표 도착 0/5). 다리 오도메트리 + Cartographer + 다리 로봇용 Nav2 설정을 launch 인자로 덧씌우면 정밀도 57~64 %, Nav2 5/5 도착'),
			bullet('가상 IMU가 시뮬 시계/벽시계 차이로 회전량을 부풀리던 문제를 찾아 수정. 공식 자료의 문제점(Nav2 속도 설정, 걷기 명령 시간 제한 없음 등) 5건 기록'),
			bullet('결과를 팀장 보고서(그림·표)로 정리하고 공유용 배포판(센서·이동·SLAM·Nav2)을 만듦'),
		],
		next: [
			bullet('중간 발표(10/20) 내용 보완: 공식 11장 대형 모델 기능(말로 걷기·카메라 설명·말로 장소 가기)과 OpenClaw 에이전트 시연 결과 정리'),
			bullet('SLAM 남은 약점 개선: 긴 복도 루프 닫힘, 벽 두 겹 현상. 느린 보행·IMU 스캔 보정 방식 비교'),
			bullet('실기체 도착 시 공식 스택 그대로 브링업하고 가상 하드웨어 3개만 실제 드라이버로 교체, 시뮬과 같은 시험으로 비교'),
			bullet('공식 튜토리얼(라이다·IMU·SLAM·Nav2 장) 한국어화 시작, 제조사 문의(시스템 이미지 제공·번역 허락)'),
		],
		photos: [PH.라이다, PH.지도],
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
