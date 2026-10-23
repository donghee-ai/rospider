"""``speech.awake`` 대역 — 6마이크 배열·WonderEcho Pro 깨움 장치.

실물은 깨움말("hello hi wonder")을 들으면 각도를 돌려준다. 대역은
``in/`` 폴더에 글 파일이 생기면 "깨어난" 것으로 친다 (``tools/say.py``).
각도는 없으므로 ``True``(공식 코드가 ``int()``로 바꾸면 1)를 돌려준다.
"""
from typing import Any

from speech import _backend
from speech.speech import pending_texts


class CircleMic:
	"""공식 ``awake.CircleMic(port, awake_word, mic_type, enable_setting)``."""

	def __init__(self, *args: Any, **kwargs: Any) -> None:
		self._dir = _backend.voice_dir() / 'in'

	def start(self) -> None:
		"""장치 시작 — 폴더만 준비한다."""
		print(f'[speech] 마이크 대역: {self._dir} 에 글 파일이 오면 깨어난다',
			flush=True)

	def wakeup(self) -> Any:
		"""글 파일이 기다리고 있으면 True, 아니면 False."""
		return bool(pending_texts(self._dir))


class WonderEchoPro(CircleMic):
	"""공식 ``awake.WonderEchoPro(port)`` — 같은 대역."""
