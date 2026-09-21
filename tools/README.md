---
id: index-tools
title: 호스트 도구
type: index
status: active
updated: 2026-09-21
tags: [index, tools, remote]
related: [index-root, guide-setup-ko, guide-setup-en]
---

# tools/

**호스트에서 쓰는 스크립트.** 컨테이너 안에서 도는 것은 `ws/src/rospider_sim/tools/`에 있다.

## 목록

| 파일 | 무엇 |
| --- | --- |
| `remote_view.sh` | SSH로 접속한 곳에서 이 PC 화면(:0)을 VNC로 보기 |
| `novnc.sh` | 그 화면을 브라우저로 보기. 클라이언트 설치가 필요 없다 |

## 작성 규약

- 호스트 환경(도커 밖)에만 의존하는 것만 여기 둔다
- `set -euo pipefail`로 시작한다
- `pkill -f`로 자기 자신을 잡지 않도록, 패턴은 스크립트 이름과 겹치지 않게 쓴다

## 상위

[../README.md](../README.md)
