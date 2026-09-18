---
id: doc-contributing
title: 협업 규칙
type: design
status: active
updated: 2026-09-18
tags: [git, pr, workflow]
related: [index-root, doc-conventions, log-changelog]
---

# 협업 규칙

**GitHub Flow + 태그 버전 관리 + PR 리뷰**로 갑니다.
git이 익숙하지 않아도 이 문서대로만 하면 됩니다.

---

## 1. 큰 그림

브랜치는 `main` 하나와 작업용 브랜치들뿐입니다.

```
main ─────●─────────●─────────●─────────●
           \       /   \     /
     feature/arm-ik   feature/gazebo-world
```

- `main`은 **항상 빌드가 되는 상태**를 유지합니다
- 작업은 항상 새 브랜치에서 하고, PR을 거쳐 `main`에 들어옵니다
- 마일스톤마다 `main`에 **태그**를 붙여 되돌아갈 지점을 만듭니다

`develop`, `release`, `hotfix` 같은 브랜치는 만들지 않습니다.
3주짜리 프로젝트에 다섯 갈래는 과합니다.

---

## 2. 기본 규칙 네 개

1. **`main`에 직접 푸시 금지.** 항상 PR로
2. 브랜치 이름은 `feature/무엇`, `fix/무엇`, `docs/무엇`
3. PR은 **한 명 이상 리뷰 후** 머지
4. `main`은 항상 빌드되는 상태 유지

---

## 3. 작업 흐름

### 3-1. 최신 상태 받기

작업 시작 전에 항상 합니다.

```bash
git checkout main
git pull origin main
```

### 3-2. 브랜치 만들기

```bash
git checkout -b feature/arm-ik
```

이름 규칙:

| 접두사 | 쓸 때 | 예시 |
| --- | --- | --- |
| `feature/` | 새 기능 | `feature/block-detector` |
| `fix/` | 버그 수정 | `fix/gripper-collision` |
| `docs/` | 문서만 | `docs/setup-guide-en` |
| `chore/` | 설정, 정리 | `chore/dockerfile-slim` |

영어 소문자와 하이픈만 씁니다. 한글, 공백, 대문자는 쓰지 않습니다.

### 3-3. 작업하고 커밋

```bash
git status                    # 뭐가 바뀌었나 확인
git add 파일이름               # git add . 는 조심해서
git commit -m "feat: 팔 역기구학 수치해 구현"
```

**`git add .` 는 가급적 쓰지 마세요.** 빌드 산출물이나 큰 파일이 딸려 들어갑니다.
`git status`로 먼저 보고 필요한 것만 추가하세요.

### 3-4. 올리기

```bash
git push origin feature/arm-ik
```

처음 올릴 때 `--set-upstream` 하라는 메시지가 나오면 그대로 복사해서 치면 됩니다.

### 3-5. PR 만들기

GitHub 웹에서 `Compare & pull request` 버튼을 누릅니다.
템플릿이 자동으로 뜨니 채워 넣으세요.

### 3-6. 리뷰받고 머지

리뷰어가 코멘트를 달면 같은 브랜치에서 고치고 다시 푸시하면 PR이 자동 갱신됩니다.
승인되면 **Squash and merge**로 머지합니다. 커밋 기록이 깔끔해집니다.

머지 후 로컬 정리:

```bash
git checkout main
git pull origin main
git branch -d feature/arm-ik
```

---

## 4. 커밋 메시지

```
<타입>: <무엇을 했는지 한 줄>
```

| 타입 | 뜻 |
| --- | --- |
| `feat` | 새 기능 |
| `fix` | 버그 수정 |
| `docs` | 문서 |
| `refactor` | 동작 그대로, 구조만 개선 |
| `chore` | 설정, 빌드, 잡일 |
| `test` | 테스트 |

좋은 예:

```
feat: 젠가 블록 OBB 기반 파지 자세 산출
fix: Gazebo에서 팔이 중력에 처지는 문제 (게인 추가)
docs: 영문 셋업 가이드 MuJoCo 절 동기화
```

나쁜 예:

```
수정
asdf
update
작업중
```

한국어로 써도 됩니다. **무엇을 했는지 알아볼 수 있으면 됩니다.**

---

## 5. 태그로 버전 관리

마일스톤을 달성하면 `main`에 태그를 붙입니다.
**데모 당일 뭔가 터졌을 때 돌아갈 지점**이 되므로 반드시 챙깁니다.

```bash
git checkout main
git pull origin main
git tag -a v0.1-urdf-loaded -m "URDF가 Gazebo에 로드됨"
git push origin v0.1-urdf-loaded
```

### 계획된 태그

| 태그 | 조건 |
| --- | --- |
| `v0.1-urdf-loaded` | Gazebo에서 모델 로드, RViz 표시 |
| `v0.2-arm-moveit` | MoveIt2로 팔 목표 자세 도달 |
| `v0.3-sim-pick` | 시뮬에서 블록 1개 집어 놓기 |
| `v0.4-sim-stack` | 시뮬에서 3층 적층 성공 |
| `v0.5-real-bringup` | 실기체에서 팔·주행 개별 동작 |
| `v0.6-real-pick` | 실기체에서 블록 1개 집어 놓기 |
| `v1.0-demo` | 데모 확정판 |

되돌아가기:

```bash
git checkout v0.4-sim-stack     # 그 시점 코드로 이동
git checkout main               # 돌아오기
```

---

## 6. 데모 전 브랜치 동결

**데모 24시간 전부터 `main` 머지를 멈춥니다.** 버그 수정만 허용합니다.

데모 직전 머지가 데모를 죽입니다. 새 기능은 아무리 좋아 보여도
데모 후로 미루세요.

---

## 7. 커밋하면 안 되는 것

`.gitignore`에 넣어뒀지만 `git add .` 로 뚫릴 수 있으니 주의하세요.

| 대상 | 이유 |
| --- | --- |
| `ws/build/`, `ws/install/`, `ws/log/` | 빌드 산출물. 수백 MB |
| `ws/src/` 안의 외부 저장소 | 클론해서 쓰는 것. 우리 코드 아님 |
| `*.bag`, `*.db3` | ROS 기록 파일. 매우 큼 |
| 카메라 캘리브레이션 결과 | 기체마다 다름. 별도 관리 |
| API 키, 토큰 | 절대 금지 |

실수로 큰 파일을 커밋했다면 **푸시하기 전에** 알려주세요.
푸시된 뒤에는 정리가 훨씬 귀찮아집니다.

---

## 8. 가이드는 양쪽 다 고치기

`guide/ko/SETUP.md`와 `guide/en/SETUP.md`는 **내용이 같아야 합니다.**
한쪽만 고치면 금방 갈라집니다.

PR 템플릿에 체크박스가 있으니 반드시 확인하세요.
영어가 부담되면 한국어 쪽을 먼저 고치고 PR에
"영문 동기화 필요" 라고 적어두면 됩니다. 다른 사람이 이어받습니다.

---

## 9. 충돌이 났을 때

`main`이 바뀐 뒤 내 브랜치를 머지하려는데 충돌이 나는 경우입니다.

```bash
git checkout feature/내브랜치
git fetch origin
git merge origin/main
# 충돌 파일을 열어 <<<<<<< ======= >>>>>>> 부분을 직접 정리
git add 정리한파일
git commit
git push
```

**겁먹지 말고 물어보세요.** 혼자 `git reset --hard` 같은 걸 치다가
작업을 날리는 경우가 훨씬 많습니다.

---

## 10. 자주 쓰는 명령

| 명령 | 뜻 |
| --- | --- |
| `git status` | 지금 상태 확인 (제일 자주 씀) |
| `git log --oneline -10` | 최근 커밋 10개 |
| `git diff` | 아직 add 안 한 변경 내용 |
| `git branch` | 내 브랜치 목록 |
| `git checkout -` | 직전 브랜치로 |
| `git stash` | 작업을 잠시 치워두기 |
| `git stash pop` | 치워둔 작업 되살리기 |

---

## 11. 기록 남기기

코드만 올리고 끝내지 않습니다. 세 곳에 나눠 남깁니다.

| 무엇 | 어디 |
| --- | --- |
| 기능이 들어오고 빠진 사실 | `CHANGELOG.md` |
| 왜 그렇게 정했는지 | `docs/decisions/` (ADR) |
| 뭐가 안 되고 어떻게 고쳤는지 | `docs/issues/` → `docs/history/` |

상세 규칙은 [docs/08-conventions.md](docs/08-conventions.md).

---

## 12. 저장소 설정 (관리자용)

GitHub 저장소 Settings에서 한 번만 해두면 됩니다.

- Branches → Add branch protection rule → `main`
  - Require a pull request before merging
  - Require approvals: 1
- General → Pull Requests
  - Allow squash merging만 켜기
  - Automatically delete head branches 켜기
