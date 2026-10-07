"""Isaac Sim 백엔드의 ROS 쪽: 로봇 모델·ros2_control·제어기.

    ros2 launch rospider_isaac isaac_control.launch.py

Isaac 앱은 별도 컨테이너에서 돈다 (`tools/isaac_sim.sh start`). 그 브리지가
`/isaac_joint_states`를 내고 `/isaac_joint_commands`를 받는다. 여기서는
`topic_based_ros2_control`로 그 둘을 ros2_control 하드웨어로 묶어, Gazebo와
**같은 제어기**(leg/arm/gripper JointTrajectoryController,
joint_state_broadcaster)를 올린다 — 작업 코드는 백엔드가 바뀐 것을 모른다.
"""
import os

from ament_index_python.packages import (
	get_package_prefix, get_package_share_directory
)
from launch import LaunchDescription
from launch.actions import TimerAction
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

CONTROLLERS = (
	'joint_state_broadcaster', 'leg_controller', 'arm_controller',
	'gripper_controller'
)
SPAWN_DELAY = 3.0  # s, controller_manager가 하드웨어를 올린 뒤
UPDATE_RATE = 100  # Hz


def generate_launch_description() -> LaunchDescription:
	"""robot_state_publisher·controller_manager·제어기 spawner."""
	description = get_package_share_directory('rospider_sim_description')
	xacro_file = os.path.join(description, 'urdf', 'rospider_sim.urdf.xacro')
	controllers = os.path.join(description, 'config', 'ros2_controllers.yaml')
	simplify = os.path.join(
		get_package_prefix('rospider_sim_description'), 'lib',
		'rospider_sim_description', 'make_sim_urdf'
	)
	robot_description = ParameterValue(
		Command([simplify, ' ', xacro_file, ' backend:=isaac']), value_type=str
	)
	rsp = Node(
		package='robot_state_publisher',
		executable='robot_state_publisher',
		output='screen',
		parameters=[{
			'robot_description': robot_description,
			'use_sim_time': True
		}],
	)
	control = Node(
		package='controller_manager',
		executable='ros2_control_node',
		output='screen',
		# 제어 주기는 Gazebo(물리 250 Hz에 맞춘 250)보다 낮춘다 — Isaac 물리
		# 200 Hz, 실시간 계수 1 아래
		parameters=[controllers, {
			'robot_description': robot_description,
			'use_sim_time': True,
			'update_rate': UPDATE_RATE
		}],
	)
	services = Node(
		package='rospider_isaac',
		executable='isaac_services_node',
		output='screen',
		parameters=[{'use_sim_time': True}],
	)
	spawners = [
		Node(
			package='controller_manager',
			executable='spawner',
			arguments=[name, '--controller-manager', '/controller_manager'],
			output='screen'
		) for name in CONTROLLERS
	]
	return LaunchDescription(
		[
			rsp, control, services,
			TimerAction(period=SPAWN_DELAY, actions=spawners)
		]
	)
