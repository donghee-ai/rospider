---
id: index-docker
title: 개발 컨테이너
type: index
status: active
updated: 2026-09-20
tags: [index, docker, environment]
related: [index-root, guide-setup-ko, guide-simulation-ko, doc-simulation, adr-0005]
---

# docker/

ROS2 Jazzy (Ubuntu 24.04) + Gazebo Harmonic + MoveIt2 + MuJoCo 개발 환경.
배포판을 Humble에서 옮긴 이유는 [ADR-0005](../결정기록/ADR-0005-jazzy-dev-container.md).
**Isaac Sim은 포함하지 않는다.** 별도 이미지와 RTX GPU가 필요하다.

## 파일

| 파일 | 무엇 |
| --- | --- |
| `Dockerfile` | 이미지 정의 |
| `docker-compose.yml` | 마운트, X11, GPU 설정 |
| `run.sh` | 빌드·실행·워크스페이스 빌드 래퍼 |

## 사용

```bash
./run.sh build      # 최초 1회
./run.sh shell      # 컨테이너 진입
./run.sh build-ws   # 워크스페이스 빌드
./run.sh down       # 종료
```

자세한 절차는 [../2-우리가한것/실행방법/ko/SETUP.md](../docs/2-우리가한것/실행방법/ko/SETUP.md).

## 설계

- **워크스페이스는 호스트 마운트.** `../ws`를 `/home/dev/ws`로 연결.
  컨테이너를 지워도 코드는 남는다
- 호스트와 같은 UID/GID로 사용자를 만들어 파일 권한 문제를 피한다
- `network_mode: host` — ROS2 DDS 디스커버리를 위해 필요
- GPU 없는 환경은 `docker-compose.yml`의 `deploy:` 블록을 지운다

## 작성 규약

- **패키지를 추가하면 `Dockerfile`에 반영하고 이 README에 이유를 적는다.**
  "누가 언제 왜 넣었는지" 모르는 의존이 쌓이면 이미지가 비대해진다
- 이미지가 바뀌면 [../CHANGELOG.md](../CHANGELOG.md)에 한 줄
- 실험용 패키지는 이미지에 넣지 말고 컨테이너 안에서 임시 설치한다.
  계속 쓰게 되면 그때 Dockerfile로 올린다
- 버전은 가급적 고정한다. `latest`는 어제 되던 게 오늘 안 되게 만든다

## 상위

[../README.md](../README.md)
