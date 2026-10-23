"""공식 11장(large_models) 노드가 import하는 비공개 SDK ``speech``의 대역.

공식 저장소에는 ``speech`` 모듈이 없다 (실물 Jetson 이미지에만 있는 것으로
추정, 미확인). 공식 파일을 고치지 않고 가상 로봇에서 돌리기 위해 공식 코드가
부르는 호출면만 같은 이름으로 둔다 — ``speech.speech``(LLM·VLM·TTS·ASR·
오디오)와 ``speech.awake``(마이크 깨움).

- LLM·VLM은 ``config/llm.yaml`` 한 곳의 제공자(anthropic·openai·mock)로 보낸다
- 마이크·스피커가 없으므로 말 대신 글: ``~/rospider_voice/in/``의 텍스트
  파일이 "들은 말", 답은 ``out/``에 남는다 (``tools/say.py``)

실물 Jetson에는 ws_official을 깔지 않으므로 진짜 SDK와 겹치지 않는다.
근거: docs/3-사실과출처/리서치-OpenClaw와공식11장코드.md 1절.
"""
