#!/usr/bin/env python3
"""센서 전처리와 상태 추정을 띄운다. **실기체와 같은 체인이다.**

    /scan_raw ─→ laser_filters ─/scan→ rf2o ─/odom_rf2o→ ┐
                                                         ├─ ekf_node
    /imu_corrected ─→ imu_filter_madgwick ─/imu─────────┘   → /odom + TF

실기체 경로와 한 칸씩 대응한다 (실기체 → 시뮬).

- LD19 드라이버 → `/scan_raw`  ⇒  시뮬 라이다 500빔 → `/scan_raw`
- `laser_filters` (0.2~15 m) → `/scan`  ⇒  같은 설정 + 각도 크롭
  (드라이버가 하던 몫)
- `ros_robot_controller/imu_raw` → `imu_calib` → `imu_corrected`
  ⇒  gz IMU 250Hz → `imu_lowpass_node`(5개 평균 + 자이로 편향 빼기) → `imu_corrected`
- `imu_filter_madgwick` → `/imu`  ⇒  같은 노드, 같은 파라미터
- `rf2o` + `ekf_node` → `/odom`  ⇒  같음. 단 기본 `ekf_legged.yaml`은 rf2o 입력을 끄고
  다리 오도메트리(`/odom_gait`) + 자이로만 쓴다 (공식 `ekf.yaml`은 `legged_ekf:=false`)

`imu_calib` 자리는 시뮬 전용 `imu_lowpass_node`가 맡는다. gz IMU에도 자이로 편향이
있어, 멈춰 있을 때 축마다 평균을 잡아 뺀다.

rf2o·EKF 파라미터는 공식 값 그대로다 (rf2o 5Hz, publish_tf=false — TF는
EKF가 낸다). 토픽 이름도 실기체와 같다 (규칙.md 3부 예외).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
	"""라이다 필터·IMU 필터·rf2o·EKF(·RViz)를 올린다."""
	share = get_package_share_directory('rospider_navigation')
	use_sim_time = LaunchConfiguration('use_sim_time')
	rviz = LaunchConfiguration('rviz')

	scan_filter = Node(
		package='laser_filters',
		executable='scan_to_scan_filter_chain',
		name='laser_filter',
		output='screen',
		parameters=[
			os.path.join(share, 'config', 'lidar_filters.yaml'), {
				'use_sim_time': use_sim_time
			}
		],
		remappings=[('scan', '/scan_raw'), ('scan_filtered', '/scan')],
	)

	# 실기체와 같은 파라미터. use_mag는 자력계가 없으므로 false, world_frame은 enu
	imu_filter = Node(
		package='imu_filter_madgwick',
		executable='imu_filter_madgwick_node',
		name='imu_filter',
		output='screen',
		parameters=[
			{
				'fixed_frame': 'imu_link',
				'use_mag': False,
				'publish_tf': False,
				'world_frame': 'enu',
				'orientation_stddev': 0.05,
				'use_sim_time': use_sim_time,
			}
		],
		remappings=[('imu/data_raw', '/imu_corrected'), ('imu/data', '/imu')],
	)

	rf2o = Node(
		package='rf2o_laser_odometry',
		executable='rf2o_laser_odometry_node',
		name='rf2o_laser_odometry',
		parameters=[
			{
				'laser_scan_topic': '/scan',
				'odom_topic': '/odom_rf2o',
				# TF는 EKF만 낸다. 둘 다 내면 odom→base_footprint가 두 벌이
				# 되어 TF가 깨진다
				'publish_tf': False,
				'base_frame_id': 'base_footprint',
				'odom_frame_id': 'odom',
				'init_pose_from_topic': '',
				'freq': 5.0,
				'verbose': False,
				'use_sim_time': use_sim_time,
			}
		],
	)

	ekf = Node(
		package='robot_localization',
		executable='ekf_node',
		name='ekf_filter_node',
		output='screen',
		parameters=[
			os.path.join(share, 'config', 'ekf.yaml'), {
				'use_sim_time': use_sim_time
			}
		],
		# 공식과 같은 이름으로 낸다. robot_localization의 기본 출력은
		# odometry/filtered다
		remappings=[('odometry/filtered', 'odom')],
		condition=UnlessCondition(LaunchConfiguration('legged_ekf')),
	)
	# 다리 로봇용 입력으로 덮어쓴 EKF (다리 오도메트리 + yaw rate만).
	# 공식 입력은 제자리 회전에서 위치가 1 m 넘게 흘렀다 (config/ekf_legged.yaml)
	ekf_legged = Node(
		package='robot_localization',
		executable='ekf_node',
		name='ekf_filter_node',
		output='screen',
		parameters=[
			os.path.join(share, 'config', 'ekf.yaml'),
			os.path.join(share, 'config', 'ekf_legged.yaml'), {
				'use_sim_time': use_sim_time
			}
		],
		remappings=[('odometry/filtered', 'odom')],
		condition=IfCondition(LaunchConfiguration('legged_ekf')),
	)

	rviz_node = Node(
		package='rviz2',
		executable='rviz2',
		name='rviz2',
		arguments=['-d', os.path.join(share, 'rviz', 'sim.rviz')],
		parameters=[{
			'use_sim_time': use_sim_time
		}],
		condition=IfCondition(rviz),
	)

	return LaunchDescription(
		[
			DeclareLaunchArgument('use_sim_time', default_value='true'),
			DeclareLaunchArgument(
				'rviz', default_value='true', description='RViz도 함께 띄울지'
			),
			DeclareLaunchArgument(
				'legged_ekf',
				default_value='true',
				description='다리 오도메트리 EKF (false면 공식 입력 그대로)'
			),
			scan_filter,
			imu_filter,
			rf2o,
			ekf,
			ekf_legged,
			rviz_node,
		]
	)
