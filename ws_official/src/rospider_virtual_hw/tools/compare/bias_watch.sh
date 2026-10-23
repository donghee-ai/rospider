#!/usr/bin/env bash
# 판이 시작될 때마다 imu_calib가 잡은 자이로 편향을 적는다 (실험-0025)
OUT=/home/dev/ws_official/compare/bias.tsv
while true; do
	pid=$(pgrep -f "[r]oute_drive (tb3_house|aws_small_house)|[n]av_check (tb3_house)" | head -1)
	if [ -z "$pid" ]; then sleep 3; continue; fi
	args=$(pgrep -af "[c]ompare(_truth)?.sh (slam|nav)" | head -1 | sed -E 's/.*compare(_truth)?\.sh //')
	printf '%s\t%s\t%s\n' "$(date +%H:%M)" "$args" "$(grep -h '자이로 편향 \[' /tmp/robot.log | tail -1 | sed 's/.*편향 //')" >> $OUT
	while kill -0 "$pid" 2>/dev/null; do sleep 3; done
done
