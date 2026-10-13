---
id: index-docker
title: 개발 컨테이너
type: index
status: active
updated: 2026-10-13
tags: [index, docker, environment]
related: [index-root, guide-setup-ko, guide-simulation-ko, doc-simulation, adr-0005, exp-0003, doc-environment]
---

# docker/

**ROS 2 Humble (Ubuntu 22.04) + Gazebo Fortress** + MuJoCo 개발 환경. 실기체(Jetson)와 공식 위키가
22.04 + Humble이라 같은 배포판으로 정했다 ([실험-0003](../docs/2-우리가한것/실험-0003-22.04이식.md)).
예전 Jazzy(24.04) 판은 지웠다 — 그때 결과는 실험-0001·0002, 파일은 git 이력에.
**Isaac Sim은 별도 이미지**(`Dockerfile.isaac`, 6.1, RTX GPU 필요).

## 파일

| 파일 | 무엇 |
| --- | --- |
| `Dockerfile` | 개발 이미지 `rospider-dev:humble` |
| `Dockerfile.isaac` | Isaac Sim 6.1 이미지 `rospider-isaac:humble` (위 이미지 위에 얹음) |
| `docker-compose.yml` | 마운트, X11, GPU 설정 (`dev`, `isaac`) |
| `run.sh` | 빌드·실행·워크스페이스 빌드 래퍼 |
| `roboseasy_bashrc.sh` | 컨테이너 셸 설정 |
| `host-dds-lan-block.sh` | 호스트용. 컨테이너가 `network_mode: host`라 DDS·Gazebo 멀티캐스트가 집 LAN으로 나가 인터넷이 끊겼다 (2026-10-13). NIC 이그레스(tc)에서 239.255.0.0/16만 떨어뜨린다. 컨테이너·compose는 그대로. `sudo … apply` 한 번, 실기체를 LAN으로 붙일 때 `remove` |
| `host-dds-lan-block.service` | 위 스크립트를 재부팅 후에도 유지하는 systemd 단위 (설치법은 파일 머리) |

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
