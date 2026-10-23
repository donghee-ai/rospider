---
id: index-root
title: rospider
type: index
status: active
updated: 2026-10-23
tags: [project, entry]
related: [doc-quickstart, index-packages, index-agents, index-follow, index-ours, index-facts, index-notes, index-blocked, doc-rules, log-changelog, index-docs, index-official, index-ws]
---

# rospider

팀 저장소: https://github.com/rospider/rospider (비공개, 조직 `rospider`). 브랜치 규칙은 [CONTRIBUTING.md](CONTRIBUTING.md). 공유판(센서·이동·SLAM·Nav2만)은 `tools/make_release.sh` → https://github.com/donghee-ai/rospider-share.

Hiwonder ROSpider(6족 보행 로봇 + 6축 팔)의 **공식 자료를 따라하고, 한국어로 옮기고,
강의 영상으로 만드는** 프로젝트.

---

## 폴더 다섯 개가 전부다

번호 순서대로 보면 된다.

| 폴더 | 무엇이 있나 | 언제 여나 |
| --- | --- | --- |
| **[1-따라하기](docs/1-따라하기/)** | 공식 교재를 그대로 따라한 기록 | 강의 자료를 만들 때 |
| **[2-우리가한것](docs/2-우리가한것/)** | 공식에 없는데 우리가 해 본 것 + 실행 방법 | 시뮬레이션을 돌릴 때 |
| **[3-사실과출처](docs/3-사실과출처/)** | 확인된 사실과 그 근거 | 숫자를 인용할 때 |
| **[4-메모](docs/4-메모/)** | 아직 확정 안 된 것 | 참고만 |
| **[5-막힌것](docs/5-막힌것/)** | 오래 막혔던 문제와 해결 | 같은 데서 막혔을 때 |

**1번과 2번을 섞지 않는다.** 강의 자료는 1번만 쓴다 — 공식 교재와 화면이 같아야 하기 때문이다.

---

## 처음이라면

1. **[docs/3-사실과출처/프로젝트개요](docs/3-사실과출처/프로젝트개요.md)** — 뭘 만드는 프로젝트인지 (5분)
2. **[docs/3-사실과출처/확인한사실](docs/3-사실과출처/확인한사실.md)** — 지금까지 확인된 것 전부 (15분)
3. **[QUICKSTART.md](QUICKSTART.md)** — 설치 → 한 줄 기동 → 흩뿌린 젠가 (자세히는 [SETUP.md](docs/2-우리가한것/실행방법/ko/SETUP.md))

## 코드는 어디 있나

| 폴더 | 무엇 |
| --- | --- |
| `docker/` | 개발 환경 (Ubuntu 22.04 + ROS 2 Humble + Gazebo Fortress로 확정). `./run.sh shell`로 들어간다 |
| `ws/src/` | 우리가 만든 ROS 2 패키지 13개 ([ws/](ws/README.md) 예전 스택 작업 공간) — 시뮬과 무관한 구조 + Gazebo·Isaac 백엔드 ([목록](ws/src/README.md)). 한 줄 기동: `ros2 launch rospider_bringup sim.launch.py` |
| `ws_official/` | 공식 뼈대 스택 — 공식 패키지를 고치지 않고 가상 하드웨어 위에서 돌린다 ([README](ws_official/README.md)). `docker/run.sh official` |
| `tools/` | 원격 화면 보기 같은 잡다한 스크립트, 팀 공유용 배포판 만들기 `make_release.sh` (`release/`에 배포판 README·가져오기 스크립트) |
| `reports/` | 날짜별 보고 원고 (팀장 보고 — 노션에 붙이는 쉬운 말 + 그림). 근거는 `docs/`의 실험 기록 ([목록](reports/README.md)) |
| `.github/` | CI와 검사 스크립트 셋 ([목록](.github/README.md)) |
| `physical_class/` | 수업 과제 (Isaac Sim RGB+Depth 융합 집기). git 제외 — 별도 저장소 [rospider-sensor-fusion](https://github.com/donghee-ai/rospider-sensor-fusion) |

## 그 밖에

| 파일 | 무엇 |
| --- | --- |
| [규칙.md](규칙.md) | 폴더·문서 작성 규칙 |
| [CHANGELOG.md](CHANGELOG.md) | 원장 (하나뿐) — 무엇이 언제 추가·제거됐나 |
| [QUICKSTART.md](QUICKSTART.md) | 빠른 시작 (설치 → 기동 → 젠가) |
| [AGENTS.md](AGENTS.md) | AI 에이전트용 진입점 |
| [ONBOARDING.md](ONBOARDING.md) | ROS·도커가 처음인 사람용 |
| `결정기록/` | 왜 그렇게 정했는지 (로컬 전용, 저장소에 없음) |
