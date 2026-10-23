#!/usr/bin/env bash
# 공식 스택 띄우기·끄기 (rospider-official 컨테이너 안에서).
#   stack.sh world [인자…]   시뮬 세계 (로그 /tmp/sim_world.log)
#   stack.sh isaac [인자…]   Isaac 백엔드의 ROS 쪽 (Isaac 앱은 호스트에서 isaac_sim.sh start, BRIDGE_ARGS=--official)
#   stack.sh robot [인자…]   공식 로봇 스택 (로그 /tmp/robot.log) — world 다음에
#   stack.sh overlay [인자…] 우리 덧씌우기 (로그 /tmp/overlay.log) — robot official_ekf:=false 다음에
#   stack.sh stop-overlay    덧씌우기만 끈다
#   stack.sh stop-robot      공식 로봇 스택만 끈다
#   stack.sh stop            둘 다 끈다
set -o pipefail
source /home/dev/ws/install/setup.bash
source /home/dev/ws_official/install/setup.bash
case "${1:-}" in
  world) shift; nohup ros2 launch rospider_virtual_hw sim_world.launch.py "$@" > /tmp/sim_world.log 2>&1 & ;;
  isaac) shift; nohup ros2 launch rospider_virtual_hw isaac_world.launch.py "$@" > /tmp/sim_world.log 2>&1 & ;;   # Isaac 백엔드 (앱은 호스트 isaac_sim.sh start)
  robot) shift; nohup ros2 launch rospider_virtual_hw robot.launch.py "$@" > /tmp/robot.log 2>&1 & ;;
  overlay) shift; nohup ros2 launch rospider_sim_overlay overlay.launch.py "$@" > /tmp/overlay.log 2>&1 & ;;
  stop-overlay)
    # launch에 INT를 주고 끝나길 기다린다 — 2초 뒤 바로 돌아오면 Nav2 노드들이 산 채 남아
    # 다음 덧씌우기와 겹친다 (bt_navigator 둘 → "unknown goal response" → 목표 실패, 실험-0026)
    pkill -INT -f "[r]os2 launch rospider_sim_overlay"
    for i in $(seq 1 15); do pgrep -f "[r]os2 launch rospider_sim_overlay" >/dev/null || break; sleep 1; done
    pkill -9 -f "[r]os2 launch rospider_sim_overlay"
    for p in "[l]eg_odometry" "[o]dom_publisher" "[e]kf_node" "[c]artographer" "[c]md_vel_relay" "[g]ait_node" \
             "nav2_[m]ap_server" "nav2_[a]mcl" "nav2_[l]ifecycle_manager" "nav2_[c]ontroller" "nav2_[s]moother" \
             "nav2_[p]lanner" "nav2_[b]ehaviors" "nav2_[b]t_navigator" "nav2_[v]elocity_smoother" \
             "nav2_[w]aypoint_follower" "[e]xplore_lite" "[m]ap_trinary"; do pkill -9 -f "$p"; done ;;
  stop-robot)
    pkill -INT -f "[r]os2 launch rospider_virtual_hw robot" ; sleep 3
    for p in "[_]_node:=robot_state_publisher" "[r]os_robot_controller/lib" "[s]ervo_controller/lib" \
             "[m]ove_controller" "[s]earch_kinematics" "[e]kf_node" "[i]mu_filter" "[a]pply_calib" \
             "[r]f2o" "[l]d19_sim" "[a]urora_sim" "[s]can_to_scan" "[s]tatic_transform" \
             "[j]oint_state_publisher" "[o]led_show" "[i]nit_pose"; do
      pkill -9 -f "$p"
    done ;;
  stop)
    "$0" stop-overlay
    "$0" stop-robot
    pkill -INT -f "[r]os2 launch rospider_virtual_hw" ; sleep 3
    for p in "[i]gn gazebo" "[p]arameter_bridge" "[s]im_robot_state_publisher" "[s]im_services_node"; do
      pkill -9 -f "$p"
    done ;;
  *) echo "usage: $0 {world|robot|overlay|stop-overlay|stop-robot|stop}"; exit 1 ;;
esac
