"""프런티어 탐색 + 의미 지도 — 처음 보는 집을 돌며 VLM이 이름을 붙인다.

먼저 공식 로봇 스택과 덧씌우기 ``overlay odom:=leg slam:=cartographer
nav:=legged_slam``이 떠 있어야 한다. explore_lite(외부, ws_official/src/
external)가 Nav2에 프런티어 목표를 보내고, ``semantic_mapper``가 N초마다 팔
카메라를 VLM에 보여 물건·방 이름과 지도 좌표를 기억한다.

	ros2 launch rospider_openclaw explore.launch.py            # 둘 다
	ros2 launch rospider_openclaw explore.launch.py explore:=false   # 의미 지도만
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
	"""launch 설명."""
	share = get_package_share_directory('rospider_openclaw')
	return LaunchDescription([
		DeclareLaunchArgument('explore', default_value='true'),
		DeclareLaunchArgument('semantic', default_value='true'),
		# explore_run.sh는 삼값 지도를 먼저 띄워 로봇 칸이 빈 칸이 된 뒤 이 launch를
		# 부른다(trinary:=false)
		DeclareLaunchArgument('trinary', default_value='true'),
		Node(
			package='rospider_openclaw', executable='map_trinary',
			output='screen',
			condition=IfCondition(LaunchConfiguration('trinary')),
		),
		Node(
			package='explore_lite', executable='explore', name='explore_node',
			output='screen',
			parameters=[os.path.join(share, 'config', 'explore.yaml')],
			condition=IfCondition(LaunchConfiguration('explore')),
		),
		Node(
			package='rospider_openclaw', executable='semantic_mapper',
			output='screen',
			parameters=[os.path.join(share, 'config', 'semantic_mapper.yaml')],
			condition=IfCondition(LaunchConfiguration('semantic')),
		),
	])
