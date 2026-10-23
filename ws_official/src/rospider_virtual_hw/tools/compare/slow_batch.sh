#!/usr/bin/env bash
# IMU 변형 + 대본 주행, 더 천천히(직진 0.6배·회전 0.4배) 두 판 연달아. 로그 /tmp/slow_batch.log
# 각 판: fresh_map.sh(덧씌우기 재기동·출발점) → slow_run.sh(주행·저장·채점)
cd /home/dev/ws_official/compare
for r in 1 2; do
	echo "=== 판 $r 시작 $(date +%T)"
	bash fresh_map.sh >/dev/null 2>&1
	LIN=0.6 ANG=0.4 bash slow_run.sh slam_overlay_imu_slower_tb3_r$r
	echo "=== 판 $r 끝 $(date +%T)"
done
echo BATCH_DONE
