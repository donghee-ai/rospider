---
id: pkg-virtual-hw-tools-compare
title: 공정 비교 판 보조 스크립트 (compare/에서 옮김)
type: reference
status: active
updated: 2026-10-23
tags: [tools, compare, slam, scripts]
related: [pkg-virtual-hw, exp-0025, exp-0026]
---

# 공정 비교 판 보조 스크립트

`ws_official/compare/`(결과물, git 밖)에 섞여 있던 스크립트 20개를 2026-10-23 여기로 옮겼다.
결과물 폴더에 두면 이력이 남지 않아서다. 결과물(`results.tsv`·지도·로그·기록)은 그대로 `ws_official/compare/`다.
대부분 컨테이너 안에서 `bash <이름>`으로 돌리며, 경로는 `/home/dev/ws_official/compare` 기준이다.
본편 도구(`compare.sh`·`stack.sh`·`scenes.sh`)는 한 단계 위 `tools/`에 있고, 목록은 [패키지 README](../../README.md) '시험 도구' 절이다.

| 파일 | 무엇 | 상태 |
| --- | --- | --- |
| `fresh_map.sh` · `finish_map.sh` · `demo_slam_on.sh` | 직접 조종 지도: 덧씌우기 SLAM 새로 띄우기 → 궤적 닫고 저장·채점 → 시연용 켜기 | 쓰는 중 (콘솔 지도 세션과 같은 일) |
| `pilot.py` | 지도를 보면서 손으로 모는 조종석 (콘솔 전 도구). 결과 폴더는 환경변수 `OUT` | 콘솔로 대체됨 |
| `odom_watch.sh` · `bag_watch.sh` · `bias_watch.sh` | 판이 돌 때 오도메트리 기록·bag 기록·자이로 편향을 따라 적는 감시기 (실험-0025) | 판 돌릴 때 |
| `calib_peek.py` · `scan_dump.py` · `scan_stat.py` | 기동 직후 보정 창, LiDAR 구간별 거리, 빔 통계 탐침 (실험-0025) | 진단용 |
| `slow_run.sh` · `slow_batch.sh` | IMU 변형 + 대본 주행을 느리게 (중계 배율은 `cmd_vel_relay`의 `linear_scale`·`angular_scale`) | 비교용 |
| `batch_official7.sh` · `start7.sh` · `stop_batch.sh` | 실험-0025 묶음 7 재개·멈춤 (그날 전용) | 기록용, 다시 쓸 일 없음 |
| `scene_chain.sh` · `scene_chain2.sh` | 발표 시각 자료 묶음 (실험-0026 장면) | 기록용 |
| `kill_runs.sh` · `kill_scenes.sh` | 돌고 있는 묶음·판·장면을 전부 멈춤 (패턴이 파일 안에만 있어 자기 자신을 안 죽인다) | 쓰는 중 |
