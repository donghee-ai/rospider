#!/usr/bin/env bash
# 돌고 있는 묶음·판을 전부 멈춘다 (명령줄에 패턴이 안 보이게 파일로)
T=/home/dev/ws_official/src/rospider_virtual_hw/tools
for p in "[b]atch_official[0-9]*.sh" "[c]ompare_truth.sh" "[c]ompare.sh (slam|nav)" "[n]av_check tb3_house" "[r]oute_drive (tb3_house|aws_small_house)" "[t]ools/truth_odom.py" "[b]ag record -o /home/dev/ws_official/compare/bags" "[c]md_vel_relay"; do pkill -f "$p"; done
sleep 2
$T/stack.sh stop >/dev/null 2>&1
for p in "[c]omponent_container_isolated" "[a]mcl" "[c]ontroller_server" "[p]lanner_server" "[b]t_navigator" "[b]ehavior_server" "[s]moother_server" "[w]aypoint_follower" "[v]elocity_smoother" "[l]ifecycle_manager" "[m]ap_server" "[c]artographer_node" "[c]artographer_occupancy"; do pkill -9 -f "$p"; done
sleep 2
echo "--- 남은 것"; pgrep -af "[r]os2 launch|[c]ompare|[n]av_check|[r]oute_drive|[c]artographer|[i]gn gazebo|[b]atch_official|[b]ag record" | cut -c1-90
