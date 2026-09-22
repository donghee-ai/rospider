---
id: index-root
title: rospider
type: index
status: active
updated: 2026-09-22
tags: [project, entry]
related: [index-agents, doc-overview, log-changelog, index-docs, index-guide, index-docker, index-packages, index-tools, guide-simulation-ko, doc-findings, index-reference, index-reproduce, index-experiments, index-drafts]
---

# rospider

Hiwonder ROSpider 헥사포드(18DOF + 6DOF 팔)의 공식 자료를 따라하고,
한국어화하고, 강의 영상으로 만드는 프로젝트.

내부 검토용 문서. 외부 배포하지 않음.

**확인한 사실만 보려면 [docs/14-findings](docs/14-findings.md), 출처는 [reference/](reference/).**

> **AI 에이전트는 [AGENTS.md](AGENTS.md)부터 읽으세요.**

## 처음 온 팀원

**[ONBOARDING.md](ONBOARDING.md) 부터 읽으세요.** ROS나 도커가 처음이어도
따라 할 수 있게 써 뒀습니다. 30분~1시간.

## 폴더

| 폴더 | 무엇이 있나 |
| --- | --- |
| [docs/](docs/) | **확정된 것** — 사실, 규칙, 조사 결과 |
| [reproduce/](reproduce/) | 공식 튜토리얼을 그대로 따라한 기록 (번역·영상의 원본) |
| [experiments/](experiments/) | 공식에 없는데 우리가 해 본 것 |
| [reference/](reference/) | 외부 자료 출처 — 위키, 상품 페이지, 저장소 |
| [guide/](guide/) | 실행 절차서 (한국어·영문) |
| [drafts/](drafts/) | **확정 전** — 사실로 인용하지 말 것 |

## 문서

| 문서 | 내용 |
| --- | --- |
| [AGENTS](AGENTS.md) | AI 에이전트 진입점. 그래프 탐색 규칙 |
| [CLAUDE](CLAUDE.md) | Claude Code 세션 규칙 |
| [ONBOARDING](ONBOARDING.md) | 팀원 온보딩. ROS·도커 입문 포함 |
| [CONTRIBUTING](CONTRIBUTING.md) | 협업 규칙. 브랜치, PR, 커밋, 태그 |
| [CHANGELOG](CHANGELOG.md) | 원장. 기능 추가·제거 전체 기록 |
| [01-overview](docs/01-overview.md) | 프로젝트 범위, 확정 사항, 미정 사항 |
| [02-hardware](docs/02-hardware.md) | ROSpider 스펙, 컨트롤러, 제약 |
| [07-references](docs/07-references.md) | 참고 저장소와 문헌 |
| **[14-findings](docs/14-findings.md)** | **확인한 사실만 모은 문서** |
| [reference/](reference/) | 자료 출처 — 위키·상품 페이지·저장소·산출물 |
| [08-conventions](docs/08-conventions.md) | 저장소 규칙. 폴더, 기록 체계, ROS 패키지 |
| [09-doc-schema](docs/09-doc-schema.md) | 문서 스키마와 폴더별 작성 규약 |
| [10-kit-comparison](docs/10-kit-comparison.md) | 키트 등급별 구성·가격과 기대효과 |
| [11-controller-comparison](docs/11-controller-comparison.md) | 컨트롤러 비교와 보유 Dev Kit 활용안 |
| [12-localization-plan](docs/12-localization-plan.md) | 튜토리얼 한국어화·강의 영상 계획 |
| [decisions/](docs/decisions/) | 결정 기록 (ADR) |
| [issues/](docs/issues/) | 알려진 이슈 |
| [history/](docs/history/) | 해결된 이슈 |

## 환경 구축 가이드

재현 가이드는 한국어와 영문 두 트랙으로 유지한다. 내용은 동일해야 하며,
한쪽만 고치지 않는다.

- 환경 구축: [한국어](guide/ko/SETUP.md) · [English](guide/en/SETUP.md)
- 시뮬레이션 올리기: [한국어](guide/ko/SIMULATION.md) · [English](guide/en/SIMULATION.md)

호스트에서 쓰는 스크립트는 [tools/](tools/)에 있다 (원격 화면 등).

## 빠른 시작

```bash
git clone <this-repo> ~/rospider
cd ~/rospider/docker
./run.sh build
./run.sh shell
```

자세한 내용은 위 가이드를 읽을 것.

## 디렉터리

모든 폴더에 진입점 `README.md`가 있습니다. 모든 문서에 front matter가 있고
`related` 필드가 문서 사이 연결을 만듭니다. 규칙은
[docs/09-doc-schema.md](docs/09-doc-schema.md)에 있습니다.

```
rospider/
├── AGENTS.md      AI 에이전트 진입점
├── CLAUDE.md      Claude Code 세션 규칙
├── ONBOARDING.md  팀원 온보딩 (여기부터)
├── CONTRIBUTING.md 협업 규칙
├── CHANGELOG.md   원장
├── .github/       PR·이슈 템플릿, CI
├── docs/          설계 문서 + decisions/ issues/ history/
├── guide/         재현 가이드 (ko / en 투트랙)
├── docker/        개발 컨테이너
└── ws/src/        ROS2 패키지 (rospider_*, 기능별 모듈)
```

## 상태

- 태스크: 픽앤플레이스 확정, 용접은 범위 밖
- 플랫폼: Hiwonder ROSpider + Jetson Orin Nano Super 8GB
- 실기체 도착: 2026년 10월 2주차
- 현재 단계: 시뮬레이션 환경 구축
