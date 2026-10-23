#!/usr/bin/env bash
# 묶음 7 + 기동 탐침 시작 (명령줄에 패턴이 안 보이게 파일로)
C=/home/dev/ws_official/compare
pkill -f "[c]alib_peek.py"
rm -f $C/slam_overlay_imu_tb3_house_r1.*; rm -rf $C/bags/slam_overlay_imu_tb3_house_r1
[ -f $C/calib_peek_next.txt ] && mv $C/calib_peek_next.txt $C/calib_peek_before_fix.txt
pgrep -f "[o]dom_watch.sh" >/dev/null || nohup bash $C/odom_watch.sh $C official > /tmp/odom_watch.log 2>&1 &
pgrep -f "[b]ias_watch.sh" >/dev/null || nohup bash $C/bias_watch.sh > /tmp/bias_watch.log 2>&1 &
nohup bash $C/batch_official7.sh > /tmp/batch_official7.log 2>&1 &
sleep 1
source /home/dev/ws/install/setup.bash
nohup python3 $C/calib_peek.py $C/calib_peek_after_fix.txt > /tmp/calib_peek.log 2>&1 &
sleep 2
pgrep -af "[b]atch_official7|[c]alib_peek|[o]dom_watch|[b]ias_watch" | cut -c1-60
date
