"""LLM·VLM 제공자 뒷단 — anthropic·openai 호환·mock. 설정은 ``llm.yaml`` 한 곳.

공식 코드는 ``OpenAIAPI(api_key, base_url)``에 OpenAI·OpenRouter 주소와
빈 키를 넘긴다. 대역은 그 값을 무시하고 여기 설정의 제공자·모델·환경변수
키를 쓴다. 메시지는 OpenAI 형식(``role``·``content``)으로 받고, 이미지는
``{'type': 'image', 'jpeg_b64': ...}`` 조각으로 받아 제공자마다 바꾼다.
"""
import base64
import json
import os
import pathlib
import time
from typing import Any, Final

import cv2
import numpy as np
import yaml

ENV_CONFIG: Final[str] = 'ROSPIDER_LLM_CONFIG'
ENV_PROVIDER: Final[str] = 'ROSPIDER_LLM_PROVIDER'
ENV_ANTHROPIC_KEY: Final[str] = 'ANTHROPIC_API_KEY'
ENV_OPENAI_KEY: Final[str] = 'OPENAI_API_KEY'
ENV_GATEWAY_TOKEN: Final[str] = 'OPENCLAW_GATEWAY_TOKEN'
OPENCLAW_CONFIG: Final[str] = '~/.openclaw/openclaw.json'
PACKAGE: Final[str] = 'rospider_virtual_hw'

ToolCall = list  # [id, name, args] — 공식 agent_process가 기대하는 모양


def _config_path() -> pathlib.Path:
	"""설정 파일 위치: 환경변수 → ament share → 소스 폴더 순."""
	env = os.environ.get(ENV_CONFIG)
	if env:
		return pathlib.Path(env).expanduser()
	try:
		from ament_index_python.packages import get_package_share_directory
		share = pathlib.Path(get_package_share_directory(PACKAGE))
		candidate = share / 'config' / 'llm.yaml'
		if candidate.is_file():
			return candidate
	except Exception:  # noqa: BLE001 — ament 밖에서도 돌게
		pass
	return pathlib.Path(__file__).resolve().parents[1] / 'config' / 'llm.yaml'


def load_config() -> dict[str, Any]:
	"""``llm.yaml`` 전체를 읽는다."""
	with open(_config_path(), encoding='utf-8') as file:
		return yaml.safe_load(file)


def voice_dir(config: dict[str, Any] | None = None) -> pathlib.Path:
	"""말 대신 글을 주고받는 폴더 (``in/``·``out/``을 만들어 둔다)."""
	config = config or load_config()
	root = pathlib.Path(config['voice']['dir']).expanduser()
	for sub in ('in', 'out'):
		(root / sub).mkdir(parents=True, exist_ok=True)
	return root


def gateway_token() -> str:
	"""OpenClaw 게이트웨이 토큰 — 환경변수 또는 ``~/.openclaw/openclaw.json``."""
	env = os.environ.get(ENV_GATEWAY_TOKEN)
	if env:
		return env
	path = pathlib.Path(OPENCLAW_CONFIG).expanduser()
	if not path.is_file():
		return ''
	try:
		data = json.loads(path.read_text(encoding='utf-8'))
	except json.JSONDecodeError:
		return ''
	return str(data.get('gateway', {}).get('auth', {}).get('token', ''))


def pick_provider(config: dict[str, Any]) -> str:
	"""환경변수 → 설정 → auto 규칙으로 제공자를 고른다."""
	name = os.environ.get(ENV_PROVIDER) or config['llm']['provider']
	if name != 'auto':
		return name
	if os.environ.get(ENV_ANTHROPIC_KEY):
		return 'anthropic'
	if os.environ.get(ENV_OPENAI_KEY):
		return 'openai'
	if gateway_token():
		return 'openclaw'
	return 'mock'


def encode_image(bgr: np.ndarray, config: dict[str, Any]) -> str:
	"""BGR 영상을 긴 변 제한으로 줄여 JPEG base64 문자열로."""
	max_side = int(config['llm']['image_max_side'])
	height, width = bgr.shape[:2]
	scale = min(1.0, max_side / max(height, width))
	if scale < 1.0:
		bgr = cv2.resize(bgr, (int(width * scale), int(height * scale)))
	quality = int(config['llm']['jpeg_quality'])
	ok, buffer = cv2.imencode('.jpg', bgr, [cv2.IMWRITE_JPEG_QUALITY, quality])
	if not ok:
		raise ValueError('JPEG 인코딩 실패')
	return base64.b64encode(buffer.tobytes()).decode('ascii')


class Backend:
	"""제공자 하나. ``chat``이 공통 입구다."""

	def __init__(self, config: dict[str, Any], log: Any = None) -> None:
		self._config = config
		self._log = log
		self.provider = pick_provider(config)
		llm = config['llm']
		self._timeout = float(llm['timeout_seconds'])
		self._max_tokens = int(llm['max_tokens'])
		self._client: Any = None
		self._extra_headers: dict[str, str] = {}
		if self.provider == 'anthropic':
			import anthropic
			self._client = anthropic.Anthropic(timeout=self._timeout)
			self._models = llm['anthropic']
		elif self.provider == 'openai':
			import openai
			self._client = openai.OpenAI(
				base_url=llm['openai']['base_url'], timeout=self._timeout)
			self._models = llm['openai']
		elif self.provider == 'openclaw':
			# OpenClaw 게이트웨이의 OpenAI 호환 /v1/chat/completions — 구독(setup-token)으로
			# 로그인한 게이트웨이가 모델을 부른다. model 값은 에이전트 이름(openclaw/<agent>)
			import openai
			token = gateway_token()
			if not token:
				raise ValueError('OpenClaw 게이트웨이 토큰 없음 (openclaw.json)')
			self._client = openai.OpenAI(
				base_url=llm['openclaw']['base_url'], api_key=token,
				timeout=self._timeout)
			self._models = llm['openclaw']
			self._extra_headers = {
				'x-openclaw-model': str(llm['openclaw']['backend_model'])}
		elif self.provider == 'mock':
			self._models = {'llm_model': 'mock', 'vlm_model': 'mock'}
		else:
			raise ValueError(f'모르는 제공자 {self.provider}')
		self.info(f'speech 대역 제공자 {self.provider} (llm '
			f'{self._models["llm_model"]}, vlm {self._models["vlm_model"]})')

	def info(self, text: str) -> None:
		"""로그 — ROS 로거가 있으면 그쪽, 없으면 stdout."""
		if self._log is not None:
			self._log.info(text)
		else:
			print(f'[speech] {text}', flush=True)

	def model_for(self, kind: str) -> str:
		"""``'llm'`` 또는 ``'vlm'``에 쓸 모델 이름."""
		return str(self._models[f'{kind}_model'])

	def chat(
		self,
		messages: list[dict[str, Any]],
		kind: str = 'llm',
		tools: list[dict[str, Any]] | None = None,
	) -> tuple[str, ToolCall | list]:
		"""한 번 묻는다.

		Args:
			messages: OpenAI 형식. ``system`` 역할은 첫 메시지 하나만 인정
			kind: ``'llm'``·``'vlm'`` — 모델 선택
			tools: OpenAI tools JSON (공식 function_calling이 주는 모양)

		Returns:
			(답 텍스트, 도구 호출 ``[id, name, args]`` 또는 ``[]``)
		"""
		started = time.monotonic()
		if self.provider == 'anthropic':
			result = self._chat_anthropic(messages, kind, tools)
		elif self.provider in ('openai', 'openclaw'):
			result = self._chat_openai(messages, kind, tools)
		else:
			result = self._chat_mock(messages)
		elapsed = time.monotonic() - started
		self.info(f'{self.provider} {kind} {elapsed:.1f}s → {result[0][:120]!r}'
			+ (f' 도구 {result[1][1]}' if result[1] else ''))
		return result

	# --- anthropic -------------------------------------------------------

	def _chat_anthropic(
		self,
		messages: list[dict[str, Any]],
		kind: str,
		tools: list[dict[str, Any]] | None,
	) -> tuple[str, ToolCall | list]:
		system = ''
		converted: list[dict[str, Any]] = []
		for message in messages:
			role = message['role']
			if role == 'system':
				system = str(message['content'])
				continue
			if role == 'tool':
				converted.append({
					'role': 'user',
					'content': [{
						'type': 'tool_result',
						'tool_use_id': message['tool_call_id'],
						'content': str(message['content']),
					}],
				})
				continue
			if role == 'assistant' and message.get('tool_calls'):
				blocks: list[dict[str, Any]] = []
				if message.get('content'):
					blocks.append({'type': 'text', 'text': message['content']})
				for call in message['tool_calls']:
					blocks.append({
						'type': 'tool_use', 'id': call['id'],
						'name': call['name'], 'input': call['args'],
					})
				converted.append({'role': 'assistant', 'content': blocks})
				continue
			converted.append({
				'role': role,
				'content': self._anthropic_parts(message['content']),
			})
		kwargs: dict[str, Any] = {
			'model': self.model_for(kind),
			'max_tokens': self._max_tokens,
			'messages': converted,
		}
		if system:
			kwargs['system'] = system
		if tools:
			kwargs['tools'] = [{
				'name': tool['function']['name'],
				'description': tool['function'].get('description', ''),
				'input_schema': tool['function'].get(
					'parameters', {'type': 'object', 'properties': {}}),
			} for tool in tools]
		response = self._client.messages.create(**kwargs)
		text = ''.join(
			block.text for block in response.content if block.type == 'text')
		for block in response.content:
			if block.type == 'tool_use':
				return text, [block.id, block.name, dict(block.input)]
		return text, []

	@staticmethod
	def _anthropic_parts(content: Any) -> Any:
		if isinstance(content, str):
			return content
		parts = []
		for part in content:
			if part['type'] == 'text':
				parts.append({'type': 'text', 'text': part['text']})
			elif part['type'] == 'image':
				parts.append({
					'type': 'image',
					'source': {
						'type': 'base64', 'media_type': 'image/jpeg',
						'data': part['jpeg_b64'],
					},
				})
		return parts

	# --- openai 호환 ------------------------------------------------------

	def _chat_openai(
		self,
		messages: list[dict[str, Any]],
		kind: str,
		tools: list[dict[str, Any]] | None,
	) -> tuple[str, ToolCall | list]:
		converted: list[dict[str, Any]] = []
		for message in messages:
			role = message['role']
			if role == 'assistant' and message.get('tool_calls'):
				converted.append({
					'role': 'assistant',
					'content': message.get('content') or None,
					'tool_calls': [{
						'id': call['id'], 'type': 'function',
						'function': {
							'name': call['name'],
							'arguments': json.dumps(
								call['args'], ensure_ascii=False),
						},
					} for call in message['tool_calls']],
				})
			elif role == 'tool':
				converted.append({
					'role': 'tool',
					'tool_call_id': message['tool_call_id'],
					'content': str(message['content']),
				})
			else:
				converted.append({
					'role': role,
					'content': self._openai_parts(message['content']),
				})
		kwargs: dict[str, Any] = {
			'model': self.model_for(kind),
			'max_tokens': self._max_tokens,
			'messages': converted,
		}
		if tools:
			kwargs['tools'] = tools
		if self._extra_headers:
			kwargs['extra_headers'] = self._extra_headers
		response = self._client.chat.completions.create(**kwargs)
		choice = response.choices[0].message
		text = choice.content or ''
		if choice.tool_calls:
			call = choice.tool_calls[0]
			try:
				args = json.loads(call.function.arguments or '{}')
			except json.JSONDecodeError:
				args = {}
			return text, [call.id, call.function.name, args]
		return text, []

	@staticmethod
	def _openai_parts(content: Any) -> Any:
		if isinstance(content, str):
			return content
		parts = []
		for part in content:
			if part['type'] == 'text':
				parts.append({'type': 'text', 'text': part['text']})
			elif part['type'] == 'image':
				parts.append({
					'type': 'image_url',
					'image_url': {
						'url': 'data:image/jpeg;base64,' + part['jpeg_b64'],
					},
				})
		return parts

	# --- mock ------------------------------------------------------------

	def _chat_mock(
		self, messages: list[dict[str, Any]]) -> tuple[str, list]:
		mock = self._config['llm']['mock']
		system = next(
			(str(m['content']) for m in messages if m['role'] == 'system'), '')
		for rule in mock.get('rules') or []:
			if str(rule['contains']) in system:
				return str(rule['reply']), []
		return str(mock['default']), []
