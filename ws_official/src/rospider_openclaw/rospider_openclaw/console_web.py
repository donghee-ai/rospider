"""콘솔의 HTTP 층 (aiohttp) — 경로와 JSON 모양만 안다. 로봇 일은 Console 노드에 묻는다.

HTTP:
	GET  /                 화면 (web/index.html)
	GET  /api/state        자세·참값(지도 틀)·오차·임무·길찾기·앞 거리·IMU·기억 (JSON)
	GET  /api/camera.jpg   팔 카메라 최신 장면
	GET  /api/map.png      지도 + 로봇 + 기억한 물건
	POST /api/chat         {"text": …} → {"reply": …, "log": 기록 항목}
	GET  /api/chat/log     지금까지의 대화
	POST /api/stop         멈춤 (cmd_vel 0 + 공식 traveling gait 0)
	POST /api/drive        {"vx", "wz", "slow"} 조종 한 틱 (키 놓으면 0,0 → 쉼)
	POST /api/posture      {"pose": slam|forward} 공식 자세
	                       slam: SLAM_POSE + 팔 접기 (카메라 29° 아래)
	                       forward: 공식 rtabmap 팔 자세 (카메라 거의 수평 −4°)
	POST /api/slam         {"action": start|save|stop} 지도 세션
	GET  /openclaw         OpenClaw Control UI로 (토큰 포함 주소)
"""
import asyncio
import pathlib
from typing import Any

from aiohttp import web

from rospider_openclaw import console_ops


def web_dir() -> pathlib.Path:
	"""web/ 폴더 (설치 공간, 없으면 소스 트리)."""
	try:
		from ament_index_python.packages import get_package_share_directory
		path = pathlib.Path(
			get_package_share_directory('rospider_openclaw')
		) / 'web'
		if path.exists():
			return path
	except (ImportError, LookupError):
		pass
	return pathlib.Path(__file__).resolve().parents[1] / 'web'


def make_app(node: Any) -> web.Application:
	"""aiohttp 라우팅. ``node``는 console.Console."""
	app = web.Application()
	index = web_dir() / 'index.html'

	async def root(_: web.Request) -> web.Response:
		return web.Response(text=index.read_text(encoding='utf-8'),
			content_type='text/html')

	async def state(_: web.Request) -> web.Response:
		loop = asyncio.get_running_loop()
		data = await loop.run_in_executor(None, node.state)
		node.remember_memory(data.get('memory'))
		return web.json_response(data)

	async def camera(_: web.Request) -> web.Response:
		data = node.camera_jpeg()
		if data is None:
			raise web.HTTPNotFound(text='카메라 영상이 아직 없다')
		return web.Response(body=data, content_type='image/jpeg')

	async def map_image(_: web.Request) -> web.Response:
		data = node.map_png()
		if data is None:
			raise web.HTTPNotFound(text='지도가 아직 없다')
		return web.Response(body=data, content_type='image/png')

	async def chat(request: web.Request) -> web.Response:
		body = await request.json()
		text = str(body.get('text', '')).strip()
		if not text:
			raise web.HTTPBadRequest(text='text가 비었다')
		entry = await asyncio.get_running_loop().run_in_executor(
			None, node.chat.ask, text
		)
		return web.json_response({'reply': entry['reply'], 'log': entry})

	async def chat_log(_: web.Request) -> web.Response:
		return web.json_response(node.chat.log)

	async def drive(request: web.Request) -> web.Response:
		body = await request.json()
		mode = node.drive(
			float(body.get('vx', 0.0)), float(body.get('wz', 0.0)),
			bool(body.get('slow', True))
		)
		return web.json_response({'mode': mode})

	async def posture(request: web.Request) -> web.Response:
		body = await request.json() if request.can_read_body else {}
		message = node.posture(str(body.get('pose', 'slam')))
		return web.json_response({'ok': True, 'message': message})

	async def slam(request: web.Request) -> web.Response:
		body = await request.json()
		loop = asyncio.get_running_loop()
		message = await loop.run_in_executor(
			None, node.slam.control, str(body.get('action', '')))
		return web.json_response({'ok': True, 'message': message})

	async def stop(_: web.Request) -> web.Response:
		node.stop()
		return web.json_response({'ok': True})

	async def openclaw(_: web.Request) -> web.Response:
		url = await asyncio.get_running_loop().run_in_executor(
			None, console_ops.dashboard_url
		)
		if url is None:
			raise web.HTTPNotFound(text='OpenClaw 게이트웨이가 없다')
		raise web.HTTPFound(url)

	app.add_routes([
		web.get('/', root), web.get('/api/state', state),
		web.get('/api/camera.jpg', camera), web.get('/api/map.png', map_image),
		web.post('/api/chat', chat), web.get('/api/chat/log', chat_log),
		web.post('/api/stop', stop), web.get('/openclaw', openclaw),
		web.post('/api/drive', drive), web.post('/api/posture', posture),
		web.post('/api/slam', slam),
	])
	return app
