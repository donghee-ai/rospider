#!/usr/bin/env bash
# Isaac Sim에 로봇을 올리고 WASD로 몰 수 있게 해 주는 스크립트. **호스트에서** 실행한다.
#
#   ./ws/src/rospider_isaac/tools/isaac_sim.sh usd     # URDF → USD (처음 한 번, 몇 분)
#   ./ws/src/rospider_isaac/tools/isaac_sim.sh start   # IK 서버 + Isaac Sim 창
#   ./ws/src/rospider_isaac/tools/isaac_sim.sh drive   # 보행 노드 + WASD (여기서 키를 누른다)
#   ./ws/src/rospider_isaac/tools/isaac_sim.sh stop
#
# 컨테이너 세 개가 붙어서 돈다. Gazebo 때와 노드 구성이 같고 시뮬레이터만 바뀐다.
#
#   rospider-dev     : 보행 노드 + WASD (x86)
#   rospider-ik      : 공식 kinematics.so (ARM64, qemu 에뮬레이션)
#   rospider-isaac-gui : Isaac Sim + 관절 명령 다리 (isaac_bridge.py)
#
# Isaac 창은 뜨는 데 몇 분 걸린다. `start`가 "대기 중"을 찍을 때까지 기다린다.
set -euo pipefail

REPO="$(cd "$(dirname "$0")/../../../.." && pwd)"     # .../rospider
WS="$REPO/ws"
KIN="$WS/hiwonder_rospider/src/driver/kinematics/kinematics"
BRIDGE=/home/dev/ws/src/rospider_isaac/tools/isaac_bridge.py
USD=/home/dev/ws/build/sim51/rospider.usd
# Isaac 5.1이 가져온 3.11용 Humble ROS 라이브러리. 시스템 ROS(3.10)를 source하면 섞여서 깨진다
ISAAC_ROS=/opt/isaac-venv/lib/python3.11/site-packages/isaacsim/exts/isaacsim.ros2.bridge/humble
GAIT=/home/dev/ws/src/rospider_locomotion/config/gait.yaml

case "${1:-start}" in
  usd)
    # 원본 URDF를 그대로 쓴다. 발끝 구만 남긴 단순화 URDF는 5.1에서 바닥을 뚫고 떨어졌다.
    # 필요 없는 충돌은 isaac_bridge.py가 실행 때 끈다
    docker compose -f "$REPO/docker/docker-compose.yml" exec rospider bash -lc "
      cd /home/dev/ws && source install/setup.bash && mkdir -p build/sim51 &&
      xacro src/rospider_description/urdf/rospider.xacro > build/sim51/rospider_full.urdf"
    docker run --rm --gpus all --user root --entrypoint /bin/bash \
      -e PYTHONUNBUFFERED=1 -e OMNI_KIT_ACCEPT_EULA=YES -e ACCEPT_EULA=Y -v "$WS:/home/dev/ws" rospider-isaac:humble -c "
      rm -rf /home/dev/ws/build/sim51/configuration /home/dev/ws/build/sim51/rospider.usd
      /opt/isaac-venv/bin/python /home/dev/ws/src/rospider_isaac/tools/make_usd.py \
        --urdf /home/dev/ws/build/sim51/rospider_full.urdf --out $USD 2>&1 | grep -E '임포트 결과|USD 저장'"
    ;;

  start)
    [ -d "$KIN" ] || { echo "공식 kinematics가 없다: $KIN"; exit 1; }
    [ -e "$WS/build/sim51/rospider.usd" ] || { echo "USD가 없다. 먼저: $0 usd"; exit 1; }

    if [ -z "$(docker ps -q -f name=rospider-ik)" ]; then
      docker rm -f rospider-ik >/dev/null 2>&1 || true
      docker run -d --name rospider-ik --platform linux/arm64 --network host \
        -v "$KIN:/k:ro" -v "$WS/src/rospider_locomotion/tools:/tools:ro" \
        python:3.10-slim python /tools/ik_server.py --kinematics /k >/dev/null
      echo "IK 서버 시작 (ARM64)"
    fi

    if [ -z "$(docker ps -q -f name=rospider-isaac-gui)" ]; then
      docker rm -f rospider-isaac-gui >/dev/null 2>&1 || true
      # --user root: USD 폴더를 만든 것이 root라서 그대로 맞춘다
      # --network host --ipc host: 다른 컨테이너의 ROS 노드와 DDS로 통해야 한다
      # --entrypoint /bin/bash: 베이스 이미지(osrf/ros)의 entrypoint가 시스템 ROS를 source한다.
      #   그러면 PYTHONPATH에 3.10용 rclpy가 먼저 잡혀 Isaac(3.11)이 그걸 import하다 죽는다
      docker run -d --name rospider-isaac-gui --gpus all --user root \
        --entrypoint /bin/bash \
        --network host --ipc host \
        -e PYTHONUNBUFFERED=1 -e OMNI_KIT_ACCEPT_EULA=YES -e ACCEPT_EULA=Y \
        -e DISPLAY="${DISPLAY:-:0}" -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
        -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" -e ROS_DISTRO=humble \
        -e LD_LIBRARY_PATH="$ISAAC_ROS/lib" \
        -v /tmp/.X11-unix:/tmp/.X11-unix:rw -v "$WS:/home/dev/ws" \
        rospider-isaac:humble -c "/opt/isaac-venv/bin/python $BRIDGE $USD --world /home/dev/ws/src/rospider_gazebo/worlds/rospider_room.sdf" >/dev/null
      echo "Isaac Sim 시작. 창이 뜨는 데 몇 분 걸린다"
    fi

    echo "기다리는 중... (Ctrl+C로 나가도 컨테이너는 계속 뜬다)"
    until docker logs rospider-isaac-gui 2>&1 | grep '대기 중' >/dev/null; do
      [ -n "$(docker ps -q -f name=rospider-isaac-gui)" ] || { docker logs --tail 20 rospider-isaac-gui; exit 1; }
      sleep 5
    done
    docker logs rospider-isaac-gui 2>&1 | grep -E '관절 [0-9]+개|대기 중'
    echo "준비됐다. 이제: $0 drive"
    ;;

  drive)
    # grep -q를 쓰면 안 된다. 첫 매치에서 바로 끝나 docker logs가 SIGPIPE로 죽고,
    # pipefail이 그것을 실패로 본다. 매치했는데도 "준비되지 않았다"가 뜬다.
    docker logs rospider-isaac-gui 2>&1 | grep '대기 중' >/dev/null \
      || { echo "Isaac이 아직 준비되지 않았다. $0 start 먼저"; exit 1; }
    # 보행 노드는 뒤에서 돌리고 키보드 노드를 앞에 세운다. 나가면 둘 다 함께 끝난다.
    docker compose -f "$REPO/docker/docker-compose.yml" exec -it rospider bash -lc "
      cd /home/dev/ws
      # 대괄호는 정규식으로는 g에 맞지만 이 셸의 명령줄 문자열과는 안 맞는다.
      # 그냥 'gait_node'로 쓰면 pkill이 자기를 실행한 셸까지 잡아 죽인다 (막힌 곳 13번과 같은 함정)
      pkill -f 'lib/rospider_locomotion/[g]ait_node' 2>/dev/null; sleep 1
      ros2 run rospider_locomotion gait_node --ros-args --params-file $GAIT >/tmp/gait.log 2>&1 &
      sleep 3
      ros2 run rospider_locomotion teleop_wasd_node
      pkill -f 'lib/rospider_locomotion/[g]ait_node' 2>/dev/null; true"
    ;;

  stop)
    docker rm -f rospider-isaac-gui rospider-ik >/dev/null 2>&1 || true
    echo "Isaac·IK 컨테이너 정리 완료"
    ;;

  status)
    for name in rospider-dev rospider-ik rospider-isaac-gui; do
      printf '%-20s %s\n' "$name" "$(docker ps -f name=$name --format '{{.Status}}' | head -1 || true)"
    done
    docker logs rospider-isaac-gui 2>&1 | tail -3 || true
    ;;

  *)
    echo "usage: $0 {usd|start|drive|stop|status}"; exit 1 ;;
esac
