#!/usr/bin/env bash
# 호스트에서: RL 컨테이너(rospider-isaac-rl)를 띄우고 그 안에서 스크립트를 돌린다.
#
#   ./rl/train.sh usd                         # 팔 고정 URDF → RL용 URDF → USD (처음·URDF 바꾼 뒤)
#   ./rl/train.sh calib                       # 사전 보행 부호 보정 + 연기 시험
#   ./rl/train.sh train --task Rospider-Rough-v0 --num_envs 4096 [--max_iterations N]
#   ./rl/train.sh play  --task Rospider-Rough-v0 --num_envs 32 --video
#   ./rl/train.sh export --task Rospider-Rough-v0 --checkpoint <model.pt>
#   ./rl/train.sh shell                       # 셸
#
# 결과: rl/runs/logs/rsl_rl/<experiment>/<run>/ (git 밖). 창 없이 도는 게 기본(--viz kit로 창).
# 컨테이너 안 경로: rl → /home/dev/rl, ws → /home/dev/ws (URDF·서보 사양), ws_official(ro).
set -euo pipefail
REPO="$(cd "$(dirname "$0")/.." && pwd)"
COMPOSE="$REPO/docker/docker-compose.yml"
PY=/opt/isaac-venv/bin/python
export PYTHONDONTWRITEBYTECODE=1

if [ -z "$(docker ps -q -f name='^rospider-isaac-rl$')" ]; then
  docker compose -f "$COMPOSE" --profile isaac-rl up -d isaac-rl >/dev/null
fi
run() {  # 컨테이너 안에서 스크립트 실행 (환경 변수: PYTHONPATH=rl, URDF 자리)
  docker exec -i -w /home/dev/rl \
    -e PYTHONPATH=/home/dev/rl -e ROSPIDER_WS=/home/dev/ws \
    -e PYTHONDONTWRITEBYTECODE=1 -e OMNI_KIT_ACCEPT_EULA=YES -e ACCEPT_EULA=Y \
    rospider-isaac-rl "$PY" "$@"
}
case "${1:-}" in
  usd)
    # 1) 팔 고정 URDF (ws + ws_official 둘 다 source — servo_map을 읽는다)
    docker compose -f "$COMPOSE" --profile official exec official bash -lc "
      cd /home/dev/ws && source install/setup.bash && source /home/dev/ws_official/install/setup.bash &&
      mkdir -p build/sim51/collision && TMPDIR=build/sim51/collision ros2 run rospider_sim_description make_sim_urdf \
        \$(ros2 pkg prefix rospider_sim_description)/share/rospider_sim_description/urdf/rospider_sim.urdf.xacro \
        backend:=isaac --arm-fixed > build/sim51/rospider_armfixed.urdf"
    # 2) base_link 루트·시뮬 태그 제거 (robot.prepare_urdf) → 3) Isaac Sim 6.1 임포터로 USD
    run -c "import rospider_rl.robot as r; print(r.prepare_urdf())"
    run /home/dev/ws/src/rospider_isaac/tools/make_usd.py \
      --urdf /home/dev/ws/build/sim51/rospider_rl.urdf --out /home/dev/ws/build/sim51/rospider_rl.usd --merge-fixed
    # 4) 임포터가 버린 링크 메시 충돌(볼록 껍질)을 붙인다 — 없으면 다리끼리·단 옆면을 통과한다 (실험-0028)
    run /home/dev/ws/src/rospider_isaac/tools/fix_colliders.py \
      /home/dev/ws/build/sim51/rospider_rl.usd/rospider_rl.clean/rospider_rl.clean.usda
    ;;
  calib)  shift; run scripts/calib_gait.py "$@" ;;
  train)  shift; run scripts/train.py "$@" ;;
  play)   shift; run scripts/play.py "$@" ;;
  export) shift; run scripts/export.py "$@" ;;
  shell)  docker exec -it -w /home/dev/rl rospider-isaac-rl bash ;;
  *) echo "usage: $0 {usd|calib|train|play|export|shell} [args]"; exit 1 ;;
esac
