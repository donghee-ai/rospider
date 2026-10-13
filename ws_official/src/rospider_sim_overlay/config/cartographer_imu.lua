-- 덧씌우기 SLAM 변형 (slam_extra:=cartographer_imu): 예전 스택 cartographer_2d.lua 뒤에 붙는다.
-- IMU를 Cartographer에 직접 넣는다 — 중력 방향으로 스캔을 바로 세운 뒤 높이(z)로 잘라, 몸이 기울어
-- 바닥을 맞은 먼 빔을 지운다. 공식 보행은 걷는 동안 앞으로 약 1.2° 숙이고 ±0.5° 흔들린다 (실험-0025
-- 참값: 라이다 바닥 높이 0.10 m → 3.5~5 m 앞 바닥이 벽처럼 찍힌다). 자이로는 회전 예측에도 쓰인다.
-- IMU를 쓰면 tracking_frame이 IMU 틀이어야 한다 (Cartographer 규칙). 높이는 imu_link 기준:
-- 바닥 −0.06 m(서 있을 때 base_footprint가 바닥 5 cm 아래, imu_link는 그 0.110 m 위), 라이다 +0.041 m.
options.tracking_frame = "imu_link"
TRAJECTORY_BUILDER_2D.use_imu_data = true
TRAJECTORY_BUILDER_2D.imu_gravity_time_constant = 10.
TRAJECTORY_BUILDER_2D.min_z = -0.01
TRAJECTORY_BUILDER_2D.max_z = 0.3
