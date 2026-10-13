-- 덧씌우기 SLAM 변형 (slam_extra:=cartographer_corr, 실험-0025): 예전 스택 cartographer_2d.lua 뒤에 붙는다.
-- 실시간 상관 매칭 켬 — 예전 설정은 오도메트리를 강하게 믿게 꺼 두었다(걸음 명령 오도메트리, 실험-0022).
-- 다리 오도메트리는 한 바퀴(46 m)에 위치 1.4 m·방향 10°까지 흘러, 짧은 구간을 스캔이 더 고치게 한다.
TRAJECTORY_BUILDER_2D.use_online_correlative_scan_matching = true
