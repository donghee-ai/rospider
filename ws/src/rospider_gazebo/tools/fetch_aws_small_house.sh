#!/usr/bin/env bash
# AWS RoboMaker Small House 모델(83 MB, MIT-0)을 ws/.gz_cache로 받는다. git에는 넣지 않는다.
# 월드(worlds/rospider_aws_small_house.sdf)는 model:// 경로만 담고, gazebo.launch.py가 이 폴더를 찾는다.
set -euo pipefail
CACHE="$(cd "$(dirname "$0")/../../.." && pwd)/.gz_cache"   # .../ws/.gz_cache
mkdir -p "$CACHE"
if [ ! -d "$CACHE/aws-robomaker-small-house-world/models" ]; then
  git clone --depth 1 -b ros2 https://github.com/aws-robotics/aws-robomaker-small-house-world.git \
    "$CACHE/aws-robomaker-small-house-world"
fi
echo "모델: $CACHE/aws-robomaker-small-house-world/models"
