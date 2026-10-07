"""팔 MoveIt (move_group). 시뮬 백엔드가 떠 있을 때 붙인다 (arm_controller를 쓴다).

    ros2 launch rospider_moveit_config move_group.launch.py
    ros2 run rospider_moveit_config moveit_check.py --count 10

로봇 모델은 시뮬 URDF 래퍼 xacro, 계획 틀은 base_footprint. 시뮬 시계를 쓴다.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description() -> LaunchDescription:
	"""move_group 노드 하나."""
	description = get_package_share_directory('rospider_sim_description')
	config = (
		MoveItConfigsBuilder('rospider', package_name='rospider_moveit_config')
		.robot_description(
			file_path=os.path.join(
				description, 'urdf', 'rospider_sim.urdf.xacro'
			),
			mappings={'backend': 'gazebo'}
		)
		.robot_description_semantic(file_path='config/rospider.srdf')
		.robot_description_kinematics(file_path='config/kinematics.yaml')
		.joint_limits(file_path='config/joint_limits.yaml')
		.trajectory_execution(file_path='config/moveit_controllers.yaml')
		.planning_pipelines(pipelines=['ompl'])
		.to_moveit_configs()
	)
	move_group = Node(
		package='moveit_ros_move_group',
		executable='move_group',
		output='screen',
		parameters=[config.to_dict(), {'use_sim_time': True}],
	)
	return LaunchDescription([move_group])
