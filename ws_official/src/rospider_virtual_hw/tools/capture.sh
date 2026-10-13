#!/usr/bin/env bash
# 가상 화면 :99 캡처 (보고·강의 자료용, 컨테이너 안에서).
#   capture.sh gazebo                      캡처용 Gazebo 창(3D 화면만)을 전체 화면으로 띄움
#   capture.sh rviz <설정.rviz>            RViz를 전체 화면으로 띄움
#   capture.sh still <out.png>             화면 한 장
#   capture.sh clip <out.mp4> <초> [fps]   화면 녹화
#   capture.sh lapse <out.mp4> [최대 초]   빨리 감기 녹화 (초당 1장 → 30배속, kill -INT로 끝냄)
# 잘라 낼 영역은 VIEW=gazebo|rviz (창 막대·도구줄을 뺀 3D 화면만).
# 창 관리자(fluxbox)는 끈다 — 창 테두리 없이 0,0에 전체 화면으로 놓기 위해서. 다시 보려면 view.sh start.
# 카메라 자리는 gz_cam.py, 장면 묶음은 scenes.sh.
set -o pipefail
export DISPLAY=:99
CFG=/home/dev/ws_official/src/rospider_virtual_hw/config/capture_gui.config
case "${VIEW:-gazebo}" in
	rviz) W=1870; H=970; X=25; Y=71 ;;   # RViz 메뉴·도구줄·상태줄·양옆 손잡이 제외
	*) W=1920; H=1032; X=0; Y=48 ;;      # Gazebo 위쪽 주황 막대 제외
esac
full() {
	local id
	for _ in $(seq 20); do
		id=$(xdotool search --onlyvisible --name "$1" 2>/dev/null | tail -1)
		[ -n "$id" ] && break
		sleep 1
	done
	[ -n "$id" ] && xdotool windowmove "$id" 0 0 windowsize "$id" 1920 1080 windowraise "$id"
}
grab() { echo -f x11grab -draw_mouse 0 -video_size "${W}x${H}" -i ":99+$X,$Y"; }
case "${1:-}" in
	gazebo)
		pkill -f "[f]luxbox"
		pkill -f "[r]viz2 -d"
		pkill -f "[g]azebo -g"
		nohup ign gazebo -g --gui-config "$CFG" > /tmp/gz_cap.log 2>&1 &
		sleep 8
		full "Gazebo" ;;
	rviz)
		pkill -f "[f]luxbox"
		pkill -f "[r]viz2 -d"
		nohup rviz2 -d "$2" > /tmp/rviz_cap.log 2>&1 &
		sleep 8
		full "RViz" ;;
	still)
		import -window root -crop "${W}x${H}+$X+$Y" "$2" ;;
	clip)
		ffmpeg -loglevel error -y -framerate "${4:-15}" $(grab) -t "$3" \
			-vf scale=1280:-2 -c:v libx264 -preset veryfast -crf 27 \
			-pix_fmt yuv420p -movflags +faststart "$2" ;;
	lapse)
		exec ffmpeg -loglevel error -y -framerate 1 $(grab) -t "${3:-3600}" \
			-vf "scale=1280:-2,setpts=N/30/TB" -r 30 -c:v libx264 -preset veryfast \
			-crf 27 -pix_fmt yuv420p -movflags +faststart "$2" ;;
	*) echo "usage: $0 {gazebo|rviz <rviz>|still <png>|clip <mp4> <s> [fps]|lapse <mp4> [s]}"; exit 1 ;;
esac
