#!/usr/bin/env bash
# 팀 공개 저장소로 올리는 유일한 길. 로컬 저장소는 그대로 두고, 임시 복제본에서
# 비공개 경로(docs/ reports/ 규칙.md, 이 스크립트, CI 워크플로)를 전체 이력에서 지운 뒤 밀어 넣는다.
# git-filter-repo는 결정적이라(같은 입력 → 같은 커밋 id) 매번 다시 걸러도 이력이 이어진다.
#
#   bash tools/publish_team.sh https://github.com/<org>/<repo>.git            # main·develop
#   bash tools/publish_team.sh https://github.com/<org>/<repo>.git main       # 한 브랜치만
#   DRY=1 bash tools/publish_team.sh …   # 걸러만 보고 push는 안 함 (결과 경로를 찍는다)
#
# 로컬 저장소에는 절대 filter-repo를 돌리지 않는다. 직접 push도 하지 않는다 — 그러면 이력이 새 나간다.
set -euo pipefail

URL="${1:?대상 저장소 URL}"; shift
if [ $# -eq 0 ]; then BRANCHES=(main develop); else BRANCHES=("$@"); fi
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
# checks.yml: 공개판은 docs/로 가는 링크·related가 남아 검사가 실패하므로 CI를 싣지 않는다 (2026-10-13 결정)
PRIVATE=(docs reports 규칙.md tools/publish_team.sh .github/workflows/checks.yml)

# git-filter-repo: 설치돼 있으면 쓰고, 없으면 고정 판을 캐시에 받는다
FR="$(command -v git-filter-repo || true)"
if [ -z "$FR" ]; then
	FR="${XDG_CACHE_HOME:-$HOME/.cache}/rospider/git-filter-repo"
	if [ ! -s "$FR" ]; then
		mkdir -p "$(dirname "$FR")"
		curl -sSL -m 60 -o "$FR" \
			https://raw.githubusercontent.com/newren/git-filter-repo/v2.45.0/git-filter-repo
	fi
fi

WORK="$(mktemp -d -t rospider-publish.XXXXXX)"
trap '[ -n "${DRY:-}" ] || rm -rf "$WORK"' EXIT
git clone --quiet --no-local --no-checkout "$ROOT" "$WORK/repo"
cd "$WORK/repo"
for b in "${BRANCHES[@]}"; do git branch -f --no-track "$b" "origin/$b" >/dev/null; done
git remote remove origin

args=()
for p in "${PRIVATE[@]}"; do args+=(--path "$p"); done
python3 -I "$FR" --force --invert-paths "${args[@]}" >/dev/null

# 검증: 어느 커밋에도 비공개 경로가 없어야 한다
left="$(git log --all --name-only --format= | grep -cE '^(docs|reports)/|^규칙\.md$|^tools/publish_team\.sh$|^\.github/workflows/' || true)"
if [ "$left" != "0" ]; then
	echo "비공개 경로가 $left 군데 남아 있다 — push 안 함" >&2; exit 1
fi
echo "걸러낸 이력: $(git rev-list --count --all) 커밋, 브랜치 ${BRANCHES[*]}"
if [ -n "${DRY:-}" ]; then
	echo "DRY: $WORK/repo"; exit 0
fi
git push --force "$URL" "${BRANCHES[@]/#/refs/heads/}"
