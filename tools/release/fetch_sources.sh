#!/usr/bin/env bash
# 배포판에 넣지 않는 외부 소스를 받는다 (배포판 루트에서 실행). 두 번 실행해도 된다.
#   bash fetch_sources.sh            # Hiwonder 공식 소스 + rf2o
#   bash fetch_sources.sh --aws      # + AWS Small House 월드 모델 (83 MB, 선택)
# 공식 소스는 Hiwonder/ROSpider 공개 저장소(브랜치 Jetson_Nano_ROS2)를 커밋 490080f에 고정한다 —
# 우리가 검증한 사본과 같게. 라이선스는 각 저장소를 따른다 (우리 저장소에 복사해 넣지 않는 이유).
set -euo pipefail
ROOT="$(cd "$(dirname "$0")" && pwd)"
OFFICIAL_COMMIT=490080f
RF2O_COMMIT=b38c68e

if [ ! -d "$ROOT/ws/hiwonder_rospider/.git" ]; then
	git clone https://github.com/Hiwonder/ROSpider.git "$ROOT/ws/hiwonder_rospider"
fi
git -C "$ROOT/ws/hiwonder_rospider" checkout -q "$OFFICIAL_COMMIT"
# 원본 클론은 ws/ 안에 있지만 빌드하지 않는다 (공식 패키지는 ws_official/src/hiwonder 사본으로 빌드) — 음성 패키지가 x86에서 깨져 전체가 멈춘다
touch "$ROOT/ws/hiwonder_rospider/COLCON_IGNORE"
# 원본 클론은 ws/ 안에 있지만 빌드하지 않는다 (공식 패키지는 ws_official/src/hiwonder 사본으로 빌드) — 음성 패키지가 x86에서 깨져 전체가 멈춘다
touch "$ROOT/ws/hiwonder_rospider/COLCON_IGNORE"
# 공식 URDF·메시: 예전 스택 시뮬 URDF가 이 패키지(rospider_description)를 include 한다
ln -sfn ../hiwonder_rospider/src/simulations/rospider_description "$ROOT/ws/src/rospider_description"
# 공식 뼈대 스택 사본 (compose가 /home/ubuntu/ros2_ws/src 로도 붙인다 — 공식 코드가 하드코딩한 실물 경로)
mkdir -p "$ROOT/ws_official/src"
rm -rf "$ROOT/ws_official/src/hiwonder"
cp -r "$ROOT/ws/hiwonder_rospider/src" "$ROOT/ws_official/src/hiwonder"

if [ ! -d "$ROOT/ws/src/rf2o_laser_odometry/.git" ]; then
	git clone https://github.com/MAPIRlab/rf2o_laser_odometry.git "$ROOT/ws/src/rf2o_laser_odometry"
fi
git -C "$ROOT/ws/src/rf2o_laser_odometry" checkout -q "$RF2O_COMMIT"

if [ "${1:-}" = "--aws" ]; then
	bash "$ROOT/ws/src/rospider_gazebo/tools/fetch_aws_small_house.sh"
fi
echo "받음: 공식 소스 $OFFICIAL_COMMIT, rf2o $RF2O_COMMIT$([ "${1:-}" = "--aws" ] && echo ', AWS 월드')"
