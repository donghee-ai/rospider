#!/usr/bin/env bash
# route_drive·nav_check가 돌 때마다 odom_log.py를 붙인다 (실험-0025). 인자: 결과 폴더, 스택 접두어
# (컨테이너 /tmp는 재생성 때 사라져 compare/에 둔다. 띄우기: docker exec -d rospider-official bash ~/ws_official/compare/odom_watch.sh ~/ws_official/compare official)
source /home/dev/ws/install/setup.bash
OUT="$1"; LOG=/home/dev/ws_official/src/rospider_virtual_hw/tools/odom_log.py
while true; do
	pid=$(pgrep -f "[r]oute_drive (tb3_house|aws_small_house)|[n]av_check (tb3_house)" | head -1)
	if [ -z "$pid" ]; then sleep 3; continue; fi
	args=$(pgrep -af "[c]ompare(_old|_truth)?.sh (slam|nav)" | head -1 | sed -E 's/.*compare(_old|_truth)?\.sh //')
	name=$(echo "$args" | awk -v p="$2" '{ if (p == "old") print $1 "_old_" $2 "_" $3; else print $1 "_" $2 "_" $3 "_" $4 }')
	[ -n "$name" ] || name="unknown_$(date +%H%M)"
	python3 $LOG "$OUT/$name.odom.csv" > "$OUT/$name.odom.txt" 2>&1 &
	lp=$!
	while kill -0 "$pid" 2>/dev/null; do sleep 2; done
	kill -INT "$lp"; wait "$lp"
done
