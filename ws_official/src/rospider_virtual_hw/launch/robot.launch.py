"""공식 로봇 스택을 가상 하드웨어 위에 띄운다 — 공식 ``slam/launch/include/robot.launch.py``의 대역.

    ros2 launch rospider_virtual_hw sim_world.launch.py     # 먼저
    ros2 launch rospider_virtual_hw robot.launch.py

공식 robot.launch.py가 띄우는 것을 그대로 띄우고, **하드웨어 드라이버 셋만** 바꾼다.

공식 → 여기

- ``controller/launch/controller.launch.py`` (보드·IMU 필터·EKF·OLED·
  servo_controller·arm_kinematics·move_controller) → **그대로 include**.
  보드 노드 ``ros_robot_controller``도 공식 실행 파일 — 안의 SDK ``Board``만
  시뮬 보드로 (``so_hook``)
- ``peripherals/launch/lidar.launch.py`` = LD19 드라이버 + laser_filters
  → ``ld19_sim`` + 공식 laser_filters 노드·설정 그대로
- ``peripherals/launch/depth_camera.launch.py`` = Aurora930 드라이버 + 정적
  TF 둘 → ``aurora_sim`` + 공식 정적 TF 그대로
- ``controller/launch/rf2o_laser_odometry.launch.py`` → 그대로 include
- ``controller/launch/init_pose.launch.py`` → 그대로 include
  (``init_pose:=false``로 끈다)
- 조이스틱 (``peripherals joystick_control``) → 띄우지 않는다 — 보드
  게임패드 수신기가 없다

공식 노드는 모두 ``use_sim_time`` 없이(시스템 시각) 돈다. 실물과 같다. 가상
하드웨어가 메시지에 받은 순간의 시스템 시각을 찍는다. 공식 robot.launch.py의
``sim`` 인자(기본 true → EKF use_sim_time)는 실물 시스템 이미지에 /clock이
없으므로 여기서는 false로 둔다.
"""
import os
from typing import Final

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
	DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# 공식 aurora930.launch.py의 정적 TF (depth_cam_link → 광학 프레임 둘)
CAMERA_TFS: Final[tuple[str, ...]] = ('depth_camera_link', 'rgb_camera_link')


def include(package: str, path: str, **args: str) -> IncludeLaunchDescription:
	"""공식 launch 파일 하나를 그대로 include."""
	return IncludeLaunchDescription(
		PythonLaunchDescriptionSource(
			os.path.join(get_package_share_directory(package), path)
		),
		launch_arguments=args.items(),
	)


def setup(context: object) -> list:
	"""공식 robot.launch.py와 같은 순서로."""
	peripherals = get_package_share_directory('peripherals')
	action_name = LaunchConfiguration('action_name').perform(context)
	is_init_pose = LaunchConfiguration('init_pose').perform(context) == 'true'
	# false면 공식 EKF를 띄우지 않는다 (rospider_sim_overlay odom:=cmd가 대신 띄운다)
	official_ekf = LaunchConfiguration('official_ekf').perform(context)
	# isaac이면 Isaac 브리지가 /depth_cam/*을 바로 내므로 Aurora 대역만 안 띄운다
	# (라이다는 두 백엔드 다 /sim/scan → ld19_sim → /scan_raw)
	sensors = LaunchConfiguration('sensors').perform(context)

	controller = include(
		'controller', 'launch/controller.launch.py', use_sim_time='false',
		odom_frame='odom', base_frame='base_footprint', map_frame='map',
		imu_frame='imu_link', enable_odom=official_ekf
	)
	lidar = [
		Node(  # /sim/scan → /scan_raw 변환기 — Isaac 브리지도 /sim/scan을 내므로 두 백엔드 공통
			package='rospider_virtual_hw', executable='ld19_sim',
			output='screen'
		),
		Node(  # 공식 lidar.launch.py의 필터 노드 그대로
			package='laser_filters',
			executable='scan_to_scan_filter_chain',
			output='screen',
			parameters=[
				os.path.join(peripherals, 'config/lidar_filters_config.yaml')
			],
			remappings=[('scan', 'scan_raw'), ('scan_filtered', 'scan')],
		),
	]
	camera = [
		*([Node(
			package='rospider_virtual_hw', executable='aurora_sim',
			output='screen'
		)] if sensors == 'gazebo' else []),
		*(
			Node(
				package='tf2_ros',
				executable='static_transform_publisher',
				arguments=[
					'0', '0', '0', '-1.57', '0', '-1.57', 'depth_cam_link',
					frame
				],
			) for frame in CAMERA_TFS
		),
	]
	rf2o = include('controller', 'launch/rf2o_laser_odometry.launch.py')
	later = [controller, *lidar, rf2o]
	if is_init_pose:
		later.append(include(
			'controller', 'launch/init_pose.launch.py', action_name=action_name
		))
	# 공식도 카메라를 먼저 띄우고 2 s 뒤 나머지를 띄운다
	return [*camera, TimerAction(period=2.0, actions=later)]


def generate_launch_description() -> LaunchDescription:
	"""인자 선언 + setup."""
	return LaunchDescription([
		DeclareLaunchArgument('action_name', default_value='slam'),
		DeclareLaunchArgument('init_pose', default_value='true'),
		DeclareLaunchArgument('official_ekf', default_value='true'),
		DeclareLaunchArgument('sensors', default_value='gazebo'),
		OpaqueFunction(function=setup),
	])
