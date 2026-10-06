#!/usr/bin/env python3
"""저장한 지도로 목표점 주행을 한다 (Nav2).

    지도(map_server) + AMCL ─→ planner ─→ controller ─/cmd_vel→ gait_node

제어기는 기본 설정(`nav2_legged.yaml`)에서 Rotation Shim + RPP, 공식
`nav2.yaml`은 DWB다 (실험-0011: RPP가 DWB보다 1.7배 빨리 도착).

먼저 떠 있어야 하는 것: gazebo.launch.py,
localization.launch.py(odom→base_footprint TF), gait_node. SLAM은 끈다 —
AMCL이 map→odom을 낸다. 둘 다 켜면 TF가 두 벌이 된다.

    ros2 launch rospider_navigation navigation.launch.py
    ros2 launch rospider_navigation navigation.launch.py map:=/path/room.yaml

목표 보내기:
    ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \\
      "{pose: {header: {frame_id: map},
               pose: {position: {x: -1.5, y: 1.5}, orientation: {w: 1.0}}}}"
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description() -> LaunchDescription:
	"""nav2_bringup을 우리 지도·파라미터로 올린다."""
	share = get_package_share_directory('rospider_navigation')
	bringup = get_package_share_directory('nav2_bringup')
	default_map = os.path.join(share, 'maps', 'room.yaml')
	# 다리 로봇용 조정판이 기본 (실험-0011: 목표 도착 392 s 실패 → 82~86 s 성공).
	# 공식 값 그대로는 params:=.../nav2.yaml
	default_params = os.path.join(share, 'config', 'nav2_legged.yaml')

	return LaunchDescription(
		[
			DeclareLaunchArgument('map', default_value=default_map),
			DeclareLaunchArgument('params', default_value=default_params),
			IncludeLaunchDescription(
				PythonLaunchDescriptionSource(
					os.path.join(bringup, 'launch', 'bringup_launch.py')
				),
				launch_arguments={
					'map': LaunchConfiguration('map'),
					'params_file': LaunchConfiguration('params'),
					'use_sim_time': 'true',
					'autostart': 'true',
					'use_composition': 'False',
				}.items(),
			),
		]
	)
