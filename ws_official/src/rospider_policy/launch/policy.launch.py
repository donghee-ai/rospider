"""policy_runner 띄우기.

    ros2 launch rospider_policy policy.launch.py onnx:=… meta:=…
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
	"""노드 하나 — 파라미터 파일 + onnx/meta 인자."""
	config = os.path.join(
		get_package_share_directory('rospider_policy'), 'config', 'policy.yaml')
	return LaunchDescription([
		DeclareLaunchArgument('onnx', description='policy.onnx 경로'),
		DeclareLaunchArgument('meta', description='policy_meta.json 경로'),
		DeclareLaunchArgument('joint_source', default_value='command'),
		DeclareLaunchArgument('obs_log', default_value=''),
		DeclareLaunchArgument('policy_weight', default_value='1.0'),
		Node(
			package='rospider_policy', executable='policy_runner',
			name='policy_runner', output='screen',
			parameters=[config, {
				'onnx_path': LaunchConfiguration('onnx'),
				'meta_path': LaunchConfiguration('meta'),
				'joint_source': LaunchConfiguration('joint_source'),
				'obs_log': LaunchConfiguration('obs_log'),
				'policy_weight': LaunchConfiguration('policy_weight'),
			}],
		),
	])
