#!/usr/bin/env bash
# 카메라 한 장 저장 — ROS 환경을 읽고 파이썬 스크립트에 인자를 넘긴다.
# 원본(Hiwonder, zsh + ~/.zshrc)과 달리 bash + ws_official setup.bash.
source /opt/ros/humble/setup.bash
[ -f /home/dev/ws/install/setup.bash ] && source /home/dev/ws/install/setup.bash
[ -f /home/dev/ws_official/install/setup.bash ] && source /home/dev/ws_official/install/setup.bash
exec python3 "$(dirname "$0")/subscribe_and_save.py" "$@"
