-- 덧씌우기 SLAM 변형 (slam_extra:=cartographer_stopscan): 예전 스택 cartographer_2d.lua 뒤에 붙는다.
-- "멈춰서 찍기"용 — route_drive ROUTE_STOP_EVERY_S 로 약 0.9 m마다 완전히 멈추면, 이동 필터를 그보다
-- 크게 두어 걷는 중 스캔은 버리고 멈춘 동안의 스캔만 지도에 넣는다 (실험-0026, 10-16 새벽).
TRAJECTORY_BUILDER_2D.motion_filter.max_distance_meters = 0.8
TRAJECTORY_BUILDER_2D.motion_filter.max_angle_radians = math.rad(15.)
TRAJECTORY_BUILDER_2D.motion_filter.max_time_seconds = 60.
