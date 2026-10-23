---
id: pkg-navigation-routes
title: routes/ — 길 따라가기 경로
type: index
status: active
updated: 2026-10-23
tags: [navigation, routes]
related: [pkg-navigation, exp-0025]
---

# routes/ — 길 따라가기 경로

`route_drive`(참값으로 조향)와 `nav_check`가 쓰는 경로점 목록이다. 월드마다 하나.

| 파일 | 무엇 |
| --- | --- |
| `tb3_house.yaml` | 집 월드 한 바퀴 (지도 그리기 공정 비교, 실험-0025) |
| `tb3_house_goals.yaml` | 집 월드 길찾기 목표 5곳 |
| `aws_small_house.yaml` | AWS 작은 집 월드 |

좌표는 월드 틀이다. 출발점은 `compare.sh`의 월드 표와 같다.
