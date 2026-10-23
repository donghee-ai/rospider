"""``speech.speech`` 대역 — 공식 노드가 부르는 이름·인자·반환 모양 그대로.

호출면은 공식 코드에서 역산했다 (agent_process.py, tts_node.py,
vocal_detect.py, large_models_examples/*). 근거:
docs/3-사실과출처/리서치-OpenClaw와공식11장코드.md 1-1절.
"""
import os
import pathlib
import time
from typing import Any

import numpy as np

from speech import _backend


class OpenAIAPI:
	"""공식 ``speech.OpenAIAPI(api_key, base_url)``.

	넘어온 키·주소는 무시하고 ``llm.yaml``의 제공자를 쓴다 (키는 환경변수).
	"""

	def __init__(self, api_key: str = '', base_url: str = '') -> None:
		self._config = _backend.load_config()
		self._backend = _backend.Backend(self._config)
		self._history: list[dict[str, Any]] = []
		self._tools: list[dict[str, Any]] | None = None
		self._model_hint = ''
		if api_key or base_url:
			self._backend.info(
				f'공식 설정의 키·주소({base_url!r})는 무시 — llm.yaml 제공자 사용')

	def llm(
		self,
		query: str,
		prompt: str = '',
		model: str = '',
		enable_search: Any = None,
		enable_think: Any = None,
	) -> str:
		"""글 한 번 묻기. ``prompt``는 시스템 메시지."""
		messages: list[dict[str, Any]] = []
		if prompt:
			messages.append({'role': 'system', 'content': prompt})
		messages.append({'role': 'user', 'content': query})
		text, _ = self._backend.chat(messages, kind='llm')
		return text

	def vllm(
		self,
		query: str,
		image: np.ndarray,
		prompt: str = '',
		model: str = '',
	) -> str:
		"""영상(BGR)과 함께 묻기."""
		messages: list[dict[str, Any]] = []
		if prompt:
			messages.append({'role': 'system', 'content': prompt})
		messages.append({
			'role': 'user',
			'content': [
				{'type': 'image',
					'jpeg_b64': _backend.encode_image(image, self._config)},
				{'type': 'text', 'text': query or 'Describe what you see.'},
			],
		})
		text, _ = self._backend.chat(messages, kind='vlm')
		return text

	def llm_tools(
		self,
		query: str,
		prompt: str,
		model: str,
		tools: list[dict[str, Any]],
		enable_search: Any = None,
		enable_think: Any = None,
	) -> tuple[str, list]:
		"""도구 호출 대화 시작. 반환 ``(답, [id, name, args] 또는 [])``."""
		self._tools = tools
		self._history = []
		if prompt:
			self._history.append({'role': 'system', 'content': prompt})
		self._history.append({'role': 'user', 'content': query})
		return self._step()

	def llm_tools_result(self, call_id: str, data: str) -> tuple[str, list]:
		"""도구 결과를 돌려주고 다음 답을 받는다."""
		self._history.append({
			'role': 'tool', 'tool_call_id': call_id, 'content': data})
		return self._step()

	def reset_tools(self) -> None:
		"""도구 대화를 비운다."""
		self._history = []
		self._tools = None

	def _step(self) -> tuple[str, list]:
		text, call = self._backend.chat(
			self._history, kind='llm', tools=self._tools)
		entry: dict[str, Any] = {'role': 'assistant', 'content': text}
		if call:
			entry['tool_calls'] = [{
				'id': call[0], 'name': call[1], 'args': call[2]}]
		self._history.append(entry)
		return text, call


class OllamaAPI(OpenAIAPI):
	"""공식 ``speech.OllamaAPI(host, timeout)`` — 같은 대역으로 보낸다."""

	def __init__(self, host: str = '', timeout: float = 60) -> None:
		super().__init__('', host)


class _VoiceLog:
	"""말 대신 글 — 답을 ``out/``에 남긴다."""

	def __init__(self, log: Any = None) -> None:
		self._config = _backend.load_config()
		self._dir = _backend.voice_dir(self._config) / 'out'
		self._log = log

	def say(self, text: str) -> None:
		"""로그·파일에 남기고 말하는 시늉으로 잠깐 기다린다."""
		line = f'{time.strftime("%H:%M:%S")} {text}'
		if self._log is not None:
			self._log.info(f'[TTS] {text}')
		else:
			print(f'[speech TTS] {text}', flush=True)
		with open(self._dir / 'tts.log', 'a', encoding='utf-8') as file:
			file.write(line + '\n')
		(self._dir / 'last_reply.txt').write_text(text, encoding='utf-8')
		voice = self._config['voice']
		seconds = min(
			float(voice['speak_max_seconds']),
			float(voice['speak_seconds_per_char']) * len(text))
		if seconds > 0:
			time.sleep(seconds)


class RealTimeOpenAITTS(_VoiceLog):
	"""공식 ``speech.RealTimeOpenAITTS(log=...)``."""

	def tts(self, text: str, model: str = '', voice: str = '') -> None:
		"""텍스트를 "말한다" — 글로 남긴다."""
		self.say(text)


class RealTimeTTS(RealTimeOpenAITTS):
	"""중국어 모드 TTS — 같은 대역."""


class OfflineRealTimeTTS:
	"""오프라인 TTS(sherpa-onnx)는 대역이 없다."""

	def __init__(self, *args: Any, **kwargs: Any) -> None:
		raise NotImplementedError(
			'오프라인 TTS는 대역이 없다 — ASR_MODE=online으로')


class RealTimeOpenAIASR:
	"""공식 ``speech.RealTimeOpenAIASR(log=...)``.

	``asr()``은 ``in/`` 폴더에서 가장 오래된 텍스트 파일 하나를 "들은 말"로
	돌려주고 지운다. 공식 흐름에서는 깨움(``awake.CircleMic.wakeup``) 바로
	뒤에 불리므로 파일이 이미 있다. 없으면 빈 문자열(= 말 없음).
	"""

	def __init__(self, log: Any = None, timeout: float = 0) -> None:
		self._dir = _backend.voice_dir() / 'in'
		self._log = log

	def update_session(self, model: str = '', language: str = '') -> None:
		"""공식 노드가 시작 때 부른다 — 대역은 할 일 없음."""

	def asr(self, model: str = '') -> str:
		"""다음 글 한 줄."""
		text = pop_text(self._dir)
		if self._log is not None:
			self._log.info(f'[ASR] {text!r}')
		return text


class RealTimeASR(RealTimeOpenAIASR):
	"""중국어 모드 ASR — 같은 대역."""


class OfflineRealTimeASR:
	"""오프라인 ASR(sherpa-onnx)은 대역이 없다."""

	def __init__(self, *args: Any, **kwargs: Any) -> None:
		raise NotImplementedError(
			'오프라인 ASR은 대역이 없다 — ASR_MODE=online으로')


def pending_texts(directory: pathlib.Path) -> list[pathlib.Path]:
	"""``in/``에 쌓인 글 파일, 오래된 순."""
	return sorted(p for p in directory.glob('*.txt') if p.is_file())


def pop_text(directory: pathlib.Path) -> str:
	"""가장 오래된 글 파일을 읽고 지운다. 없으면 빈 문자열."""
	for path in pending_texts(directory):
		try:
			text = path.read_text(encoding='utf-8').strip()
		finally:
			path.unlink(missing_ok=True)
		if text:
			return text
	return ''


def play_audio(path: str) -> None:
	"""효과음 — 파일 이름만 로그에."""
	print(f'[speech] play_audio {os.path.basename(str(path))}', flush=True)


def set_volume(volume: int) -> None:
	"""스피커 없음 — 아무것도 안 한다."""
