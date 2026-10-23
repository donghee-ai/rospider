"""임무 스택 — OpenClaw 연결 노드 + 공식 navigation_controller + 의미 지도 + 임무 감독.

먼저 집 월드와 로봇 스택, 덧씌우기 Nav2(지도 있음)가 떠 있어야 한다::

	stack.sh world world:=tb3_house x:=-1.0 y:=0.45
	stack.sh robot official_ekf:=false
	stack.sh overlay odom:=leg nav:=legged map:=<maps/tb3_house.yaml>
	ros2 launch rospider_mission mission.launch.py scenario:=house_tour

auto:=false 면 첫 단계 앞에서 멈추고, OpenClaw 스킬 ``rospider-mission``
(또는 ``~/next`` 서비스)로 한 단계씩 간다.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
	"""launch 설명."""
	openclaw = get_package_share_directory('rospider_openclaw')
	return LaunchDescription([
		DeclareLaunchArgument('scenario', default_value=''),
		DeclareLaunchArgument('auto', default_value='true'),
		Node(
			package='rospider_openclaw', executable='claw_move_control',
			output='screen',
			parameters=[os.path.join(openclaw, 'config', 'openclaw.yaml')],
		),
		Node(
			package='rospider_openclaw', executable='claw_navigation_manager',
			output='screen',
		),
		Node(
			package='large_models_examples', executable='navigation_controller',
			output='screen',
		),
		Node(
			package='rospider_openclaw', executable='semantic_mapper',
			output='screen',
			parameters=[
				os.path.join(openclaw, 'config', 'semantic_mapper.yaml')],
		),
		Node(
			package='rospider_mission', executable='mission_director',
			output='screen',
			parameters=[{
				'scenario': LaunchConfiguration('scenario'),
				'auto': LaunchConfiguration('auto'),
			}],
		),
	])
