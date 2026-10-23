-- 덧씌우기 SLAM 변형 (slam_extra:=cartographer_ceres): 예전 스택 cartographer_2d.lua 뒤에 붙는다.
-- 스캔 매칭에서 점유 공간을 더 믿는다 (기본 1 → 20). r4c 기록 재생(실험-0026, 10-15 밤): 63.8/52.9 → 65.9/56.1.
-- 느린 보행 기록(r6)에선 72.9/59.0 → 54.3/43.1로 나빠져 기본으로 쓰지 않는다 (비교용).
-- 오도메트리 가중치를 낮추거나(1e3: 56.6/46.2) 루프 닫힘을 느슨하게(0.6·sampling 0.5: 46.7/16.8) 하는 것은 나빠졌다.
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.occupied_space_weight = 20.
