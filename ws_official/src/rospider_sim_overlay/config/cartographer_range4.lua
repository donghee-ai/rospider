-- 덧씌우기 SLAM 변형 (slam_extra:=cartographer_range4): 예전 스택 cartographer_2d.lua 뒤에 붙는다.
-- 라이다 최대 거리를 4 m로 잘라 몸이 숙여 바닥을 맞은 먼 빔(1.2°면 약 4.8 m, 2°면 약 2.9 m 앞)을 쓰지 않는다
-- (실험-0025 진단: 정답 오도메트리로도 벽이 20~40 cm 띠 → 스캔끼리 어긋남). 그 밖은 빈 공간으로만 4 m까지 지운다.
TRAJECTORY_BUILDER_2D.max_range = 4.0
TRAJECTORY_BUILDER_2D.missing_data_ray_length = 4.0
