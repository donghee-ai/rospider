#!/usr/bin/env bash
# OpenClaw 에이전트를 가상 ROSpider 위에서 — 컨테이너 rospider-official 안에서.
#   openclaw_run.sh setup          처음 한 번: 설정(모델·게이트웨이 loopback·OpenAI 호환 API)·작업 공간·스킬 복사·답만 하는 에이전트 llm
#   구독(Claude CLI 백엔드): 컨테이너에 claude CLI(npm -g @anthropic-ai/claude-code) + 사용자가 그 안에서 /login 한 번. setup-token 경로는 401로 실패(2026-10-14)
#   openclaw_run.sh nodes          연결 노드 (claw_move_control, claw_navigation_manager[, navigation_controller])
#   openclaw_run.sh gateway        게이트웨이 (ROS 환경을 물려받게 여기서 띄운다). 로그 /tmp/openclaw_gateway.log
#   openclaw_run.sh tui            터미널 대화 (gateway 뒤에)
#   openclaw_run.sh ask "..."      한 번 묻기 (openclaw agent --message)
#   openclaw_run.sh stop
# 키: ANTHROPIC_API_KEY (compose가 넘김). 모델은 rospider_virtual_hw/config/llm.yaml anthropic.llm_model 한 곳.
# OpenClaw 본체 2026.10.3 (Node 24, npm 전역) — docs/3-사실과출처/리서치-OpenClaw와공식11장코드.md 2-3절
# (set -u 금지 — setup.bash가 COLCON_TRACE 미정의로 죽는다)
source /home/dev/ws/install/setup.bash
source /home/dev/ws_official/install/setup.bash
PKG=/home/dev/ws_official/src/rospider_openclaw
WS=~/.openclaw/workspace
model() {
	python3 - <<'EOF'
import yaml, pathlib
p = pathlib.Path('/home/dev/ws_official/src/rospider_virtual_hw/config/llm.yaml')
print('anthropic/' + yaml.safe_load(p.read_text())['llm']['anthropic']['llm_model'])
EOF
}
case "${1:-}" in
	setup)
		if [ -z "${ANTHROPIC_API_KEY:-}" ]; then echo "ANTHROPIC_API_KEY 없음 — 호스트에서 export 뒤 컨테이너를 다시 띄운다"; fi
		if [ ! -f ~/.openclaw/openclaw.json ]; then
			openclaw onboard --non-interactive --accept-risk --skip-health --mode local \
				--auth-choice apiKey --anthropic-api-key "${ANTHROPIC_API_KEY:-none}" --gateway-bind loopback
		fi
		openclaw models set "$(model)"
		# 구독 경로는 Claude CLI 백엔드 (setup-token은 2026-10-14 Anthropic 401 "OAuth access token is invalid" — OpenClaw 이슈 #9095·#23538).
		# 컨테이너 안에서 사용자가 `claude` → /login 한 번 (docker exec -it rospider-official claude)
		python3 - <<'PY'
import json, pathlib
p = pathlib.Path.home() / ".openclaw/openclaw.json"
d = json.loads(p.read_text())
models = d.setdefault("agents", {}).setdefault("defaults", {}).setdefault("models", {})
for m in ("anthropic/claude-opus-5-5", "anthropic/claude-sonnet-5-5"):
	models.setdefault(m, {})["agentRuntime"] = {"id": "claude-cli"}
p.write_text(json.dumps(d, indent=2, ensure_ascii=False))
PY
		timeout 20 claude auth status 2>/dev/null | grep -q "\"loggedIn\": true" || echo "Claude CLI 로그인 안 됨 — docker exec -it rospider-official claude 에서 /login"
		openclaw config set update.checkOnStart false >/dev/null 2>&1 || true
		# 공식 11장 대역(speech)이 구독 로그인된 게이트웨이를 모델처럼 쓰게: OpenAI 호환 API 켜고,
		# 스킬·도구 없이 답만 하는 에이전트 llm (workspace-llm/AGENTS.md)
		openclaw config set gateway.http.endpoints.chatCompletions.enabled true >/dev/null 2>&1 || true
		if ! openclaw agents list 2>/dev/null | grep -q "^llm\b\|[[:space:]]llm[[:space:]]"; then
			openclaw agents add llm --non-interactive --workspace "$HOME/.openclaw/workspace-llm" --model "$(model)" >/dev/null 2>&1 || true
		fi
		mkdir -p "$HOME/.openclaw/workspace-llm"; cp "$PKG/workspace-llm/AGENTS.md" "$HOME/.openclaw/workspace-llm/AGENTS.md"
		mkdir -p "$WS/skills" "$WS/images"
		# OpenClaw는 workspace 밖으로 나가는 symlink 스킬을 거부한다(symlink-escape) → 복사. setup을 다시 돌리면 갱신
		for s in "$PKG"/skills/*/; do rm -rf "$WS/skills/$(basename "$s")"; cp -r "$s" "$WS/skills/$(basename "$s")"; done
		cp "$PKG/workspace/AGENTS.md" "$WS/AGENTS.md"
		chmod +x "$PKG"/skills/*/scripts/* 2>/dev/null
		openclaw skills list --eligible 2>/dev/null | head -20 ;;
	nodes)
		nohup ros2 run rospider_openclaw claw_move_control --ros-args --params-file "$PKG/config/openclaw.yaml" > /tmp/openclaw_move.log 2>&1 &
		nohup ros2 run rospider_openclaw claw_navigation_manager > /tmp/openclaw_nav.log 2>&1 &
		if ros2 node list 2>/dev/null | grep -q bt_navigator && ! ros2 node list 2>/dev/null | grep -q navigation_controller; then
			nohup ros2 run large_models_examples navigation_controller > /tmp/openclaw_navctl.log 2>&1 &
		fi
		sleep 3; ros2 service list 2>/dev/null | grep -E "claw_" ;;
	gateway)
		nohup openclaw gateway run > /tmp/openclaw_gateway.log 2>&1 &
		sleep 4; tail -n 3 /tmp/openclaw_gateway.log ;;
	tui) exec openclaw tui ;;
	ask) shift; openclaw agent --message "$*" ;;
	stop)
		pkill -f "openclaw gateway" 2>/dev/null
		pkill -f "rospider_openclaw/claw_" 2>/dev/null
		ros2 topic pub --once /controller/cmd_vel geometry_msgs/msg/Twist "{}" >/dev/null 2>&1; echo "끔" ;;
	*) sed -n 2,9p "$0"; exit 1 ;;
esac
