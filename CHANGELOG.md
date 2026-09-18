---
id: log-changelog
title: 원장
type: log
status: active
updated: 2026-09-18
tags: [changelog, ledger]
related: [doc-conventions, index-decisions]
---

# CHANGELOG

프로젝트 원장. 무엇이 언제 들어오고 빠졌는지 여기 하나로 본다.

형식은 [Keep a Changelog](https://keepachangelog.com/ko/1.1.0/)를 따른다.
작성 규칙은 [docs/08-conventions.md](docs/08-conventions.md) 참조.

**PR을 머지할 때 작성자가 `[Unreleased]`에 한 줄 추가한다.**
뺀 기능은 왜 뺐는지 반드시 적는다.

---

## [Unreleased]

### Added
- 문서 세트 초안: 개요, 하드웨어, 시나리오, 구조, 시뮬레이션, 로드맵, 참고자료
- 개발 컨테이너 (ROS2 Humble + Gazebo Fortress + MoveIt2 + MuJoCo)
- 한국어·영문 재현 가이드
- 팀원 온보딩 문서, 협업 규칙, PR·이슈 템플릿, CI 위생 검사
- 저장소 규칙 (폴더 구조, 원장, 이슈 기록, ROS 패키지 명명)

### Changed
- 태스크를 용접에서 픽앤플레이스로 변경 — 로보시지 확인 결과 용접은 범위 밖
- 컨트롤러를 Orin Nano Super 8GB로 확정 — "Jetson Nano 8GB"는 존재하지 않는 조합
- 접촉 감지 방식 재검토 — 버스 서보가 전류·토크를 피드백하지 않아
  운동량 관측기 기반 추정 불가

### Removed
- 용접 심 트래킹 관련 설계 — 범위 밖. 참고자료만 보존
- VeriGraph 기반 플래닝 — 보류. 3×3 적층은 순서가 고정이라 플래너가 불필요.
  목표 가변 또는 실패 복구를 태스크에 넣을 때 재검토

---

<!--
태그를 붙일 때 위 [Unreleased] 내용을 아래로 내린다.

## [v0.1-urdf-loaded] - YYYY-MM-DD

### Added
- ...
-->
