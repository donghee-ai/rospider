# RobosEasy 팀 표준 셸 설정 (roboseasy_bashrc_alias_guide.md)을 이 컨테이너에 맞춘 것.
# 워크스페이스는 ~/roboseasy_ws가 아니라 /home/dev/ws, 배포판은 Humble이다.
# 환경 변수(RMW·도메인)는 여기서 바꾸지 않는다 — 규칙.md 3부 "예외" 참고.

WS=/home/dev/ws

# ── colcon 편의 기능 ──
[ -f /usr/share/colcon_argcomplete/hook/colcon-argcomplete.bash ] \
	&& source /usr/share/colcon_argcomplete/hook/colcon-argcomplete.bash
if [ -f /usr/share/colcon_cd/function/colcon_cd.sh ]; then
	source /usr/share/colcon_cd/function/colcon_cd.sh
	export _colcon_cd_root="$WS"
fi
export RCUTILS_COLORIZED_OUTPUT=1

# ── 이동 ──
alias cw="cd $WS"
alias cs="cd $WS/src"

# ── 빌드 (항상 워크스페이스 루트에서) ──
alias cb="cd $WS && colcon build --symlink-install"
alias cbs='colcon build --symlink-install --packages-select'
alias cbu='colcon build --symlink-install --packages-up-to'

# ── 소스 ──
alias sr='source /opt/ros/humble/setup.bash'
alias sb="source $WS/install/setup.bash"

# ── 정리 ──
alias cc="cd $WS && rm -rf build install log"

# ── ROS2 디버깅 단축 ──
alias rt='ros2 topic list'
alias rn='ros2 node list'
alias re='ros2 topic echo'
alias rs='ros2 service list'

# ── 빌드 + 소스를 한 번에 ──
cbsource() {
	cd "$WS" && colcon build --symlink-install --packages-select "$@" \
		&& source "$WS/install/setup.bash"
}

# ── 워크스페이스 완전 초기화 후 재빌드 ──
rebuild() {
	cd "$WS" && rm -rf build install log && colcon build --symlink-install \
		&& source "$WS/install/setup.bash"
}
