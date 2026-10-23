#!/usr/bin/env bash
# Isaac Sim 백엔드를 띄운다. **호스트에서** 실행한다.
#
#   ./ws/src/rospider_isaac/tools/isaac_sim.sh usd     # 시뮬 URDF → USD (처음·URDF를 바꾼 뒤, 몇 분)
#   ./ws/src/rospider_isaac/tools/isaac_sim.sh start   # IK 서버 + Isaac Sim (계약 토픽을 낸다)
#   ./ws/src/rospider_isaac/tools/isaac_sim.sh drive   # ROS 쪽 전체 + WASD (여기서 키를 누른다)
#   ./ws/src/rospider_isaac/tools/isaac_sim.sh stop
#
#   WORLD=room (기본, share/rospider_gazebo/worlds/rospider_<WORLD>.sdf 상자들), HEADLESS=1 (창 없이),
#   SPAWN="x y yaw" (스폰 자리, 기본 "0 0 0"), BRIDGE_ARGS="--official" (공식 뼈대 스택용 토픽 이름), ROS_DOMAIN_ID=17 (공식 컨테이너와 같이)
#
# Gazebo 때와 ROS 쪽이 같고 시뮬레이터만 바뀐다:
#
#   rospider-isaac-gui : Isaac Sim + 브리지 (isaac_bridge.py, Python 3.12)
#   rospider-dev       : ros2_control(topic_based) + 제어기 + 시뮬 서비스 + 보행 + 위치 추정
#                        (`ros2 launch rospider_bringup sim.launch.py backend:=isaac`)
#   rospider-ik        : 공식 kinematics.so (ARM64, docker compose `ik`)
#
# Isaac은 뜨는 데 몇 분 걸린다. `start`가 "대기 중"을 찍을 때까지 기다린다.
# 같은 ROS_DOMAIN_ID에 Gazebo가 떠 있으면 /clock·/joint_states가 섞인다 — 하나만 띄운다.
set -euo pipefail

REPO="$(cd "$(dirname "$0")/../../../.." && pwd)"     # .../rospider
WS="$REPO/ws"
COMPOSE="$REPO/docker/docker-compose.yml"
BRIDGE=/home/dev/ws/src/rospider_isaac/tools/isaac_bridge.py
SIM=/home/dev/ws/build/sim51
USD=$SIM/rospider.usd
WORLD_SDF=/home/dev/ws/src/rospider_gazebo/worlds/rospider_${WORLD:-room}.sdf
# 컨테이너는 root로 돈다. 바이트코드를 쓰게 두면 root 소유 tools/__pycache__가 생기고,
# 다음 colcon build(--symlink-install)가 그 폴더를 복사하려다 실패한다 → PYTHONDONTWRITEBYTECODE
# Isaac 6.1이 가져온 3.12용 Humble ROS 라이브러리. 시스템 ROS(3.10)를 source하면 섞여서 깨진다
# (5.x는 isaacsim.ros2.bridge/humble, 6.x는 isaacsim.ros2.core/humble)
ISAAC_ROS=/opt/isaac-venv/lib/python3.12/site-packages/isaacsim/exts/isaacsim.ros2.core/humble

case "${1:-start}" in
  usd)
    # Gazebo와 같은 시뮬 URDF (렌즈 링크·발 충돌·손가락 상자·서보 한계·질량, URDF수정기록).
    # 간략화한 충돌 메시는 TMPDIR에 쓰인다 — Isaac 컨테이너도 보이는 ws 안에 둔다
    docker compose -f "$COMPOSE" exec rospider bash -lc "
      cd /home/dev/ws && source install/setup.bash && mkdir -p $SIM/collision &&
      TMPDIR=$SIM/collision ros2 run rospider_sim_description make_sim_urdf \
        \$(ros2 pkg prefix rospider_sim_description)/share/rospider_sim_description/urdf/rospider_sim.urdf.xacro \
        backend:=isaac > $SIM/rospider_sim.urdf"
    docker run --rm --gpus all --user root --entrypoint /bin/bash \
      -e PYTHONUNBUFFERED=1 -e PYTHONDONTWRITEBYTECODE=1 -e OMNI_KIT_ACCEPT_EULA=YES -e ACCEPT_EULA=Y -v "$WS:/home/dev/ws" rospider-isaac:humble -c "
      rm -rf $SIM/configuration $USD
      /opt/isaac-venv/bin/python /home/dev/ws/src/rospider_isaac/tools/make_usd.py \
        --urdf $SIM/rospider_sim.urdf --out $USD 2>&1 | grep -E '임포트 결과|USD 저장'"
    ;;

  start)
    [ -e "$WS/build/sim51/rospider.usd" ] || { echo "USD가 없다. 먼저: $0 usd"; exit 1; }
    docker compose -f "$COMPOSE" up -d ik >/dev/null

    if [ -z "$(docker ps -q -f name=rospider-isaac-gui)" ]; then
      docker rm -f rospider-isaac-gui >/dev/null 2>&1 || true
      HEADLESS_ARG=""
      [ "${HEADLESS:-0}" = 1 ] && HEADLESS_ARG="--headless"
      # --user root: USD 폴더를 만든 것이 root라서 그대로 맞춘다
      # --network host --ipc host: 다른 컨테이너의 ROS 노드와 DDS로 통해야 한다
      # --entrypoint /bin/bash: 베이스 이미지(osrf/ros)의 entrypoint가 시스템 ROS를 source한다.
      #   그러면 PYTHONPATH에 3.10용 rclpy가 먼저 잡혀 Isaac(3.12)이 그걸 import하다 죽는다
      docker run -d --name rospider-isaac-gui --gpus all --user root \
        --entrypoint /bin/bash \
        --network host --ipc host \
        -e PYTHONUNBUFFERED=1 -e PYTHONDONTWRITEBYTECODE=1 -e OMNI_KIT_ACCEPT_EULA=YES -e ACCEPT_EULA=Y \
        -e DISPLAY="${DISPLAY:-:0}" -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
        -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" -e ROS_DISTRO=humble \
        -e LD_LIBRARY_PATH="$ISAAC_ROS/lib" \
        -v /tmp/.X11-unix:/tmp/.X11-unix:rw -v "$WS:/home/dev/ws" \
        rospider-isaac:humble -c "/opt/isaac-venv/bin/python $BRIDGE $USD --world $WORLD_SDF --spawn ${SPAWN:-0 0 0} $HEADLESS_ARG ${BRIDGE_ARGS:-}" >/dev/null
      echo "Isaac Sim 시작. 뜨는 데 몇 분 걸린다"
    fi

    echo "기다리는 중... (Ctrl+C로 나가도 컨테이너는 계속 뜬다)"
    until docker logs rospider-isaac-gui 2>&1 | grep '대기 중' >/dev/null; do
      [ -n "$(docker ps -q -f name=rospider-isaac-gui)" ] || { docker logs --tail 20 rospider-isaac-gui; exit 1; }
      sleep 5
    done
    docker logs rospider-isaac-gui 2>&1 | grep -E '관절 [0-9]+개|월드 모델|센서|대기 중'
    echo "준비됐다. 이제: $0 drive  (또는 ros2 launch rospider_bringup sim.launch.py backend:=isaac)"
    ;;

  drive)
    # grep -q를 쓰면 안 된다. 첫 매치에서 바로 끝나 docker logs가 SIGPIPE로 죽고,
    # pipefail이 그것을 실패로 본다. 매치했는데도 "준비되지 않았다"가 뜬다.
    docker logs rospider-isaac-gui 2>&1 | grep '대기 중' >/dev/null \
      || { echo "Isaac이 아직 준비되지 않았다. $0 start 먼저"; exit 1; }
    # ROS 쪽 전체는 뒤에서, 키보드 노드는 앞에. 나가면 둘 다 함께 끝난다.
    docker compose -f "$COMPOSE" exec -it rospider bash -lc "
      cd /home/dev/ws && source install/setup.bash
      ros2 launch rospider_bringup sim.launch.py backend:=isaac >/tmp/isaac_bringup.log 2>&1 &
      BRINGUP=\$!
      sleep 8
      ros2 run rospider_locomotion teleop_wasd_node
      kill \$BRINGUP 2>/dev/null; true"
    ;;

  stop)
    docker rm -f rospider-isaac-gui >/dev/null 2>&1 || true
    echo "Isaac 컨테이너 정리 완료 (IK 서버는 compose ik로 계속 뜬다)"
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
