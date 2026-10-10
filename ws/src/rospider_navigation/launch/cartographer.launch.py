"""Cartographer 2D로 지도를 만든다 (slam.launch.py의 slam_toolbox 대신).

    /scan + /odom + TF(odom→base_footprint) ─→ cartographer_node ─→ TF(map→odom)
                                         └→ cartographer_occupancy_grid_node ─→ /map

공식 저장소는 slam_toolbox를 쓴다. 다리 로봇 기록 재생에서 Cartographer가 더 고르게
맞아(실험-0022) 고를 수 있게 둔다: `sim.launch.py mode:=slam slam:=cartographer`.
지도 저장은 같다: `ros2 run nav2_map_server map_saver_cli -f <경로>`.
끝내기 전에 `/finish_trajectory`를 부르면 마지막 최적화까지 한다 (route_drive --save가 부른다).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
	"""cartographer_node + 점유 격자 노드."""
	config = os.path.join(
		get_package_share_directory('rospider_navigation'), 'config'
	)
	use_sim_time = LaunchConfiguration('use_sim_time')
	cartographer = Node(
		package='cartographer_ros',
		executable='cartographer_node',
		name='cartographer_node',
		output='screen',
		arguments=[
			'-configuration_directory', config,
			'-configuration_basename', 'cartographer_2d.lua'
		],
		parameters=[{'use_sim_time': use_sim_time}],
	)
	grid = Node(
		package='cartographer_ros',
		executable='cartographer_occupancy_grid_node',
		name='cartographer_occupancy_grid_node',
		output='screen',
		arguments=['-resolution', '0.05'],
		parameters=[{'use_sim_time': use_sim_time}],
	)
	return LaunchDescription([
		DeclareLaunchArgument('use_sim_time', default_value='true'),
		cartographer,
		grid,
	])
