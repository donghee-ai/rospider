#!/usr/bin/env bash
# ROSpider dev container helper.
# Usage: ./run.sh {build|shell|up|down|build-ws|clean|isaac-build|isaac}
#
# 기본 환경은 Ubuntu 22.04 + ROS 2 Humble (실기체와 같다).
# Isaac Sim은 6.1 별도 이미지 (Python 3.12 venv, ADR-0008).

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
  isaac-build)
    docker compose --profile isaac build isaac
    ;;
  isaac)
    allow_x11
    if [ -z "$(docker ps -q -f name=rospider-isaac)" ]; then
      docker compose --profile isaac up -d isaac
    fi
    docker compose exec isaac bash
    ;;
  down)
    docker compose --profile isaac down
    ;;
  clean)
    docker compose exec rospider bash -lc "rm -rf /home/dev/ws/build /home/dev/ws/install /home/dev/ws/log"
    ;;
  *)
    echo "usage: $0 {build|shell|up|down|build-ws|clean|isaac-build|isaac}"
    exit 1
    ;;
esac
