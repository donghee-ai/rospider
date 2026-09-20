#!/usr/bin/env bash
# ROSpider dev container helper.
# Usage: ./run.sh {build|shell|up|down|build-ws|clean}

set -euo pipefail
cd "$(dirname "$0")"

export HOST_UID="$(id -u)"
export HOST_GID="$(id -g)"

allow_x11() {
  if command -v xhost >/dev/null 2>&1; then
    xhost +local:docker >/dev/null 2>&1 || true
  fi
}

case "${1:-shell}" in
  build)
    docker compose build
    ;;
  up)
    allow_x11
    docker compose up -d
    ;;
  shell)
    allow_x11
    if [ -z "$(docker ps -q -f name=rospider-dev)" ]; then
      docker compose up -d
    fi
    docker compose exec rospider bash
    ;;
  build-ws)
    docker compose exec rospider bash -lc \
      "cd /home/dev/ws && colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release"
    ;;
  down)
    docker compose down
    ;;
  clean)
    docker compose exec rospider bash -lc "rm -rf /home/dev/ws/build /home/dev/ws/install /home/dev/ws/log"
    ;;
  *)
    echo "usage: $0 {build|shell|up|down|build-ws|clean}"
    exit 1
    ;;
esac
