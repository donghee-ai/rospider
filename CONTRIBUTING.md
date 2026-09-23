---
id: doc-contributing
title: 협업 규칙
type: design
status: active
updated: 2026-09-23
tags: [git, pr, workflow, convention]
related: [index-root, doc-rules, log-changelog, ref-roboseasy-convention]
---

# 협업 규칙

**RobosEasy 코드 컨벤션**을 따른다 ([출처](docs/3-사실과출처/출처-roboseasy-컨벤션.md)).
이 문서는 그중 git 규칙을 이 저장소에 맞게 옮긴 것이다. 코드 규칙은 [규칙.md](규칙.md) 3부.

---

## 1. 브랜치

```
main ────────────────●──────────────●        완료된 최종 코드
                    /              /
develop ──●────●───●──────●───────●          진행 중인 최신 코드
           \  /            \     /
      feature/sim_bringup  feature/block_detector
```

| 브랜치 | 용도 | 규칙 |
| --- | --- | --- |
| `main` | 완료된 최종 코드 | 마일스톤이 끝나면 `develop`에서 머지 |
| `develop` | 진행 중인 최신 코드 | `feature`의 머지 대상 |
| `feature/{이름}` | 기능별 작업 | `develop`에서 분기, 끝나면 `develop`으로 머지 |

- **`main`·`develop`에 직접 커밋·푸시하지 않는다.** 자기 `feature` 브랜치에서만 작업한다
- 머지 방향은 `feature → develop → main` 하나뿐이다
- 머지는 GitHub **Pull Request**로, 리뷰 1명 이상

---

## 2. 작업 흐름

```bash
# 1) develop 최신화 후 분기
git switch develop
git pull origin develop
git switch -c feature/block_detector

# 2) 작업하고 커밋 (git add . 는 피한다 — git status로 보고 필요한 것만)
git status
git add ws/src/rospider_sim/rospider_sim/block_detector_node.py
git commit -m "Add: 젠가 블록 검출 노드 추가"

# 3) 올리고 GitHub에서 develop 대상으로 PR
git push -u origin feature/block_detector
```

머지 전 충돌은 **feature 쪽에서** 푼다.

```bash
git switch feature/block_detector
git pull origin develop       # 충돌 나면 여기서 정리
git push
```

머지 후 정리:

```bash
git switch develop
git pull origin develop
git branch -d feature/block_detector
```

---

## 3. 커밋 메시지

**형식:** `Tag: 한줄 설명` — 태그는 대문자 시작, 콜론 뒤 공백 1개, 끝에 마침표 없음, 50자 안팎.
한국어로 쓴다. 설명이 더 필요하면 한 줄 비우고 본문을 쓴다.

### 기본 태그

| 태그 | 쓸 때 | 예 |
| --- | --- | --- |
| `Add:` | 새 파일·코드·기능 | `Add: 팔 역기구학 해석해 구현` |
| `Fix:` | 버그·오류·오타 | `Fix: 파지 보조가 붙은 채 시작하던 문제 수정` |
| `Improve:` | 되던 것을 더 좋게 | `Improve: 배치 오차 55 mm → 13 mm` |
| `Delete:` | 파일·코드 삭제 | `Delete: 쓰지 않는 Isaac 6.1 스크립트 제거` |
| `Merge:` | 브랜치 병합 | `Merge: feature/sim_bringup을 develop에 머지` |

### 보조 태그

| 태그 | 쓸 때 |
| --- | --- |
| `Docs:` | 문서만 (README, 가이드, 주석) |
| `Refactor:` | 동작 그대로, 구조만 정리 |
| `Style:` | 포맷·이름만 (로직 무관) |
| `Test:` | 테스트 추가·수정 |
| `Rename:` | 파일·폴더 이름 변경, 이동 |
| `Setup:` | 빌드 설정·의존성·환경 |
| `Revert:` | 이전 커밋 되돌리기 |
| `Hotfix:` | 배포된 `main` 긴급 수정 |
| `Release:` | 버전 릴리스·태깅 |

헷갈리면: 안 되던 걸 되게 → `Fix:` / 되던 걸 더 좋게 → `Improve:` /
동작 그대로 구조만 → `Refactor:` / 포맷·이름만 → `Style:` / 문서만 → `Docs:`

### 1 커밋 = 1 목적

태그를 하나로 못 정하겠으면 커밋을 나누라는 신호다.

```
# 좋은 예
Add: FSR 센서 드라이버 노드 추가
Fix: IMU 콜백 타임스탬프 오류 수정

# 나쁜 예
add: ik solver                      # 소문자 태그
Add:IK solver                       # 콜론 뒤 공백 없음
Fix: 버그 수정                       # 무엇을 고쳤는지 모름
Add: 드라이버 추가하고 IMU 버그도 수정  # 목적 두 개 → 나눈다
```

> 이 규칙을 들이기 전 커밋(`feat(sim): …` 형식)은 그대로 둔다. 이력을 다시 쓰지 않는다.

---

## 4. 버전 태그

`v` + Semantic Versioning (`vMAJOR.MINOR.PATCH`). `main`에만 붙인다.

| 자리 | 올릴 때 |
| --- | --- |
| MAJOR | 호환이 깨지는 변경 |
| MINOR | 기능 추가 (호환 유지) |
| PATCH | 버그 수정 |

```bash
git switch main
git pull origin main
git tag -a v0.3.0 -m "Release: v0.3.0"
git push origin v0.3.0
```

### 계획된 마일스톤

| 태그 | 조건 |
| --- | --- |
| `v0.1.0` | Gazebo에서 모델 로드, RViz 표시 |
| `v0.2.0` | 팔 목표 자세 도달 |
| `v0.3.0` | 시뮬에서 블록 1개 집어 놓기 |
| `v0.4.0` | 시뮬에서 3층 적층 |
| `v0.5.0` | 실기체에서 팔·주행 개별 동작 |
| `v0.6.0` | 실기체에서 블록 1개 집어 놓기 |
| `v1.0.0` | 데모 확정판 |

**데모 24시간 전부터 `main` 머지를 멈춘다.** 버그 수정(`Hotfix:`)만 허용한다.

---

## 5. 커밋하면 안 되는 것

`.gitignore`로 막아 뒀지만 `git add .`로 뚫릴 수 있다.

| 대상 | 이유 |
| --- | --- |
| `ws/build/`, `ws/install/`, `ws/log/` | 빌드 산출물 |
| `ws/src/` 안의 외부 저장소 | 우리 코드가 아니다 |
| `*.bag`, `*.db3`, `rosbag2_*/` | ROS 기록. 매우 크다 |
| 학습 가중치 등 대용량 바이너리 | 100 MB를 넘으면 push가 거부된다 |
| 개인 설정 (`.vscode/`, `.idea/`) | 남의 환경을 덮어쓴다 |
| 비밀정보 (토큰, 키, `.env`) | 한 번 push되면 이력에 영구히 남는다 |

- **공유 브랜치에 `git push --force` 금지**
- 비밀정보를 실수로 올렸다면 바로 알리고 그 키를 **폐기·재발급**한다. 커밋 삭제만으로는 안전하지 않다

---

## 6. 가이드는 양쪽 다 고치기

`docs/2-우리가한것/실행방법/ko/`와 `docs/2-우리가한것/실행방법/en/`은 **내용이 같아야 한다.**
한쪽만 고쳤다면 PR에 "영문 동기화 필요"라고 적는다. CI가 경고를 띄운다.

---

## 7. 기록 남기기

| 무엇 | 어디 |
| --- | --- |
| 기능이 들어오고 빠진 사실 | `CHANGELOG.md` |
| 왜 그렇게 정했는지 | `결정기록/` (ADR) |
| 뭐가 안 되고 어떻게 고쳤는지 | `docs/5-막힌것/` |

---

## 8. 자주 쓰는 명령

| 명령 | 뜻 |
| --- | --- |
| `git status` | 지금 상태 (제일 자주 씀) |
| `git log --oneline -10` | 최근 커밋 10개 |
| `git diff` | 아직 add 안 한 변경 |
| `git switch -` | 직전 브랜치로 |
| `git stash` / `git stash pop` | 작업 잠시 치워 두기 / 되살리기 |

**겁먹지 말고 물어본다.** 혼자 `git reset --hard`를 치다 작업을 날리는 경우가 훨씬 많다.

---

## 9. 저장소 설정 (관리자용)

`main`·`develop` 브랜치 보호 (2026-09-23 적용):

| 설정 | 값 |
| --- | --- |
| PR 필수 | 켬. **승인 수 0** — 지금은 혼자 작업해 본인 PR도 머지할 수 있어야 한다. 사람이 늘면 1로 올린다 |
| CI 통과 필수 | 저장소 위생 검사, 가이드 투트랙 동기화, 문서 그래프 검증, Python 규칙 (탭·80자) |
| 관리자에게도 적용 | 켬 — 저장소 주인도 직접 푸시하지 않는다 |
| 강제 푸시 · 삭제 | 금지 |

CI 작업 이름을 바꾸면 보호 설정의 필수 검사 이름도 같이 바꿔야 한다. 안 그러면 PR이 영영 대기한다.
