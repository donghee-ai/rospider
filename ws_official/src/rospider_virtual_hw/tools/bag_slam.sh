#!/usr/bin/env bash
# 기록 재생 SLAM (실험-0025): 같은 기록(bag)에 Cartographer 설정만 바꿔 지도를 따고 채점한다.
#   bag_slam.sh <bag 폴더> <slam_extra 이름|none> <결과 접두어> [재생 배속=1] [월드=tb3_house]
# 기록은 /scan /imu /odom /tf_static /sim/ground_truth 를 담는다 (compare 중 ros2 bag record).
# 도메인을 따로 써서(ROS_DOMAIN_ID 23, BAG_DOMAIN으로 바꿈) 돌고 있는 스택과 섞이지 않는다. 시각은 기록의 /clock.
# 예전 스택 컨테이너(rospider-dev)에서도 돈다: TOOLS=<이 폴더 사본> OVERLAY_CFG=<lua 폴더> 로 자리를 알려 준다.
# (공식 컨테이너에서는 compare.sh의 정리가 cartographer를 이름으로 다 죽여 재생이 함께 죽는다 — 판이 도는 동안은 dev에서)
source /home/dev/ws/install/setup.bash
[ -f /home/dev/ws_official/install/setup.bash ] && source /home/dev/ws_official/install/setup.bash
export ROS_DOMAIN_ID="${BAG_DOMAIN:-23}"   # 둘을 나란히 돌리려면 BAG_DOMAIN을 다르게
T="${TOOLS:-/home/dev/ws_official/src/rospider_virtual_hw/tools}"
BAG="$1"; EXTRA="$2"; OUT="$3"; RATE="${4:-1}"; WORLD="${5:-tb3_house}"
SDF=$(ros2 pkg prefix rospider_gazebo)/share/rospider_gazebo/worlds/rospider_$WORLD.sdf
NAV=$(ros2 pkg prefix rospider_navigation)/share/rospider_navigation
OVL_CFG="${OVERLAY_CFG:-$(ros2 pkg prefix rospider_sim_overlay 2>/dev/null)/share/rospider_sim_overlay/config}"
CFG=/tmp/bag_slam_$$; mkdir -p "$CFG"
if [ "$EXTRA" = none ]; then
	cp "$NAV/config/cartographer_2d.lua" "$CFG/"
else
	sed '$d' "$NAV/config/cartographer_2d.lua" > "$CFG/cartographer_2d.lua"   # 마지막 줄 return options 뺌
	cat "$OVL_CFG/$EXTRA.lua" >> "$CFG/cartographer_2d.lua"
	printf '\nreturn options\n' >> "$CFG/cartographer_2d.lua"
fi
cleanup() { pkill -f "[c]artographer_node.*$CFG"; pkill -f "[c]artographer_occupancy_grid_node.*bag_slam_$$"; pkill -f "[o]dom_tf.py $OUT"; }
trap cleanup EXIT
# 노드 자체 인자(-configuration_*)는 --ros-args 앞에 둔다 (뒤에 두면 못 읽고 죽는다)
ros2 run cartographer_ros cartographer_node -configuration_directory "$CFG" -configuration_basename cartographer_2d.lua \
	--ros-args -p use_sim_time:=true > "$OUT.carto.log" 2>&1 &
ros2 run cartographer_ros cartographer_occupancy_grid_node -resolution 0.05 \
	--ros-args -p use_sim_time:=true > "$OUT.grid.log" 2>&1 &
python3 $T/odom_tf.py "$OUT.start" > /dev/null 2>&1 &
python3 $T/odom_log.py "$OUT.odom.csv" > "$OUT.odom.txt" 2>&1 &
LOG_PID=$!
sleep 4
ros2 bag play "$BAG" --clock 100 --rate "$RATE" --topics /scan /imu /odom /tf_static /sim/ground_truth > "$OUT.play.log" 2>&1
sleep 3
ros2 service call /finish_trajectory cartographer_ros_msgs/srv/FinishTrajectory "{trajectory_id: 0}" > /dev/null 2>&1
sleep 8
ros2 run nav2_map_server map_saver_cli -f "$OUT" > "$OUT.save.log" 2>&1
kill -INT "$LOG_PID" 2>/dev/null; wait "$LOG_PID" 2>/dev/null
read SX SY SYAW < "$OUT.start"
ros2 run rospider_navigation map_check "$OUT.yaml" --world "$SDF" --start "$SX" "$SY" "$SYAW" --align 2>&1 | tail -1 | tee "$OUT.score"
python3 $T/run_plot.py "$OUT" --world "$SDF" --start "$SX" "$SY" "$SYAW" --title "$(basename "$OUT") — $(cat "$OUT.score")" > /dev/null 2>&1 || echo "그림 실패"
