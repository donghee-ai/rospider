#!/usr/bin/env bash
# 팀 공유용 배포판을 dist/rospider-share/ 에 모은다 (2026-10-13, 공유 범위: 센서·TF·RViz·이동 조작·SLAM·Nav2).
#   bash tools/make_release.sh            # 모으기
#   bash tools/make_release.sh --tar      # + dist/rospider-share.tar.gz
# 올리기: cd dist/rospider-share && git add -A && git commit -m 'Improve: …' && git push   (비공개 저장소 donghee-ai/rospider-share)
# 넣는 것: ws_official 기준 스택(가상 하드웨어·imu_calib·덧씌우기), 그것이 빌려 쓰는 예전 스택 패키지
# (월드·시뮬 URDF·Nav 설정과 채점 도구·메시지·시뮬 계약), docker 일체, 근거 문서.
# 안 넣는 것: 팔·IK·집기·선 추종·비전 앱·MoveIt·Isaac·MuJoCo·젠가 작업 (rospider_manipulation 등),
# 공식 소스·rf2o·AWS 월드 모델(fetch_sources.sh 로 받음), 실험 결과·보고서.
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
OUT="$ROOT/dist/rospider-share"
# dist/rospider-share 는 그 자체가 git 저장소(github.com/donghee-ai/rospider-share, 비공개)다 — .git 은 남기고 나머지만 새로 쓴다
find "$OUT" -mindepth 1 -maxdepth 1 ! -name .git -exec rm -rf {} + 2>/dev/null || true
mkdir -p "$OUT/ws/src" "$OUT/ws_official/src" "$OUT/docs"

# 1) ws/src 부분집합 (의존 순서: interfaces ← sim_client ← gazebo·navigation; sim_description ← description(공식))
for p in rospider_interfaces rospider_sim_client rospider_sim_description rospider_gazebo rospider_navigation; do   # locomotion(예전 보행·IK)은 exec_depend라 빌드엔 불필요 — 범위 밖
	rsync -a --exclude __pycache__ --exclude '*.pyc' "$ROOT/ws/src/$p" "$OUT/ws/src/"
done
cp "$ROOT/ws/src/README.md" "$OUT/ws/src/README.md"
# 2) ws_official (공식 사본 hiwonder/ 와 빌드 산출물은 뺌)
for p in rospider_virtual_hw imu_calib rospider_sim_overlay; do
	rsync -a --exclude __pycache__ --exclude '*.pyc' "$ROOT/ws_official/src/$p" "$OUT/ws_official/src/"
done
cp "$ROOT/ws_official/README.md" "$ROOT/ws_official/COMMANDS.md" "$OUT/ws_official/"
# 3) docker 일체 (dev·official·so 이미지, compose, LAN 차단 스크립트)
rsync -a "$ROOT/docker" "$OUT/"
# 예전 스택 보행용 IK 서버(ik)·Isaac 서비스는 범위 밖 — compose에서 뺀다 (마운트 경로가 없어 up이 실패하지 않게)
python3 - "$OUT/docker/docker-compose.yml" <<'PY'
import re, sys, pathlib
p = pathlib.Path(sys.argv[1]); s = p.read_text()
for name in ('ik', 'isaac'):
	s = re.sub(r'\n(  #[^\n]*\n)*  ' + name + r':\n(?:    .*\n|  #.*\n|\n)*?(?=(  #.*\n)*  [a-z-]+:\n|\Z)', '\n', s)
p.write_text(s)
PY
# 4) 근거 문서
for d in "docs/3-사실과출처/실행환경.md" "docs/2-우리가한것/URDF수정기록.md" "docs/2-우리가한것/TF점검.md" "docs/3-사실과출처/하드웨어.md"; do
	cp "$ROOT/$d" "$OUT/docs/"
done
cp "$ROOT/규칙.md" "$OUT/docs/"
# 5) 배포판 README·가져오기 스크립트·gitignore
cp "$ROOT/tools/release/README.md" "$OUT/README.md"
cp "$ROOT/tools/release/fetch_sources.sh" "$OUT/fetch_sources.sh"
cat > "$OUT/.gitignore" <<'G'
build/
install/
log/
__pycache__/
*.pyc
# fetch_sources.sh 가 받는 것 (우리 저장소에 넣지 않는다)
ws/hiwonder_rospider/
ws/src/rospider_description
ws/src/rf2o_laser_odometry/
ws/.gz_cache/
ws_official/src/hiwonder/
ws_official/maps_*
ws_official/compare/
*.db3
*.csv
G
echo "배포판: $OUT ($(du -sh "$OUT" | cut -f1))"
find "$OUT" -maxdepth 3 -type d | sed "s|$OUT/||" | sort | head -40
if [ "${1:-}" = "--tar" ]; then
	tar -C "$ROOT/dist" -czf "$ROOT/dist/rospider-share.tar.gz" rospider-share
	echo "묶음: $ROOT/dist/rospider-share.tar.gz ($(du -sh "$ROOT/dist/rospider-share.tar.gz" | cut -f1))"
fi
