#!/usr/bin/env bash
# 장면 묶음·캡처 정리 (패턴이 이 파일 이름과 겹치지 않게)
pkill -f "[s]cene_chain"; pkill -f "tools/[s]cenes.sh"; pkill -f "tools/[c]apture.sh"; pkill -f "[w]alk_check.py"; pkill -f "[g]z_cam.py"; pkill -f "[r]oute_drive"; pkill -f "[n]av_check"; pkill -f "[c]md_relay.py"; pkill -INT -f "[f]fmpeg"; sleep 1
/home/dev/ws_official/src/rospider_virtual_hw/tools/stack.sh stop >/dev/null 2>&1; pkill -f "[g]azebo -g"; pkill -f "[r]viz2"; sleep 2; echo "stopped: $(pgrep -af "[i]gn gazebo|[r]os2 launch|[r]viz2" | wc -l) left"
