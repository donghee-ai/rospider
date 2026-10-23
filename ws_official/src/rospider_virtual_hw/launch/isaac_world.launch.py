#!/usr/bin/env python3
"""Isaac Sim 백엔드의 ROS 쪽 (공식 뼈대용) — sim_world.launch.py의 Isaac 판.

Isaac 앱·브리지는 호스트에서 ``ws/src/rospider_isaac/tools/isaac_sim.sh start``로
띄운다 (``BRIDGE_ARGS=--official`` 로 라이다·IMU를 /sim/scan·/sim/imu로 내게).
여기서는 Gazebo 때와 같은 이름으로:
- ``sim_robot_state_publisher`` (시뮬 URDF, backend:=isaac →
  topic_based_ros2_control)
- ``sim_controller_manager`` (ros2_control_node) + ``sim_*`` 제어기
  (legs:=trajectory면 다리는 ``leg_trajectory``)
- ``isaac_services_node`` (브리지 /sim/pose_info → /sim/ground_truth,
  /sim/set_model_pose)
로봇 스택은 ``robot.launch.py sensors:=isaac``으로 띄운다 (LD19·Aurora 대역 생략).
실험-0026 (10-16).
"""
import os

from ament_index_python.packages import (
	get_package_prefix, get_package_share_directory
)
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

CONTROLLERS = (
	'sim_joint_state_broadcaster', 'sim_leg_position', 'sim_arm_position',
	'sim_gripper_position'
)
SPAWN_DELAY = 3.0  # s, controller_manager가 하드웨어를 올린 뒤
UPDATE_RATE = 100  # Hz (topic_based 하드웨어, 예전 isaac_control.launch.py와 같게)


def setup(context: object) -> list:
	"""rsp·controller_manager·spawner·시뮬 서비스."""
	description = get_package_share_directory('rospider_sim_description')
	xacro_file = os.path.join(description, 'urdf', 'rospider_sim.urdf.xacro')
	controllers = os.path.join(
		get_package_share_directory('rospider_virtual_hw'), 'config',
		'sim_controllers.yaml'
	)
	simplify = os.path.join(
		get_package_prefix('rospider_sim_description'), 'lib',
		'rospider_sim_description', 'make_sim_urdf'
	)
	robot_description = ParameterValue(
		Command([
			simplify, ' ', xacro_file, ' backend:=isaac controllers:=',
			controllers, ' controller_manager_name:=sim_controller_manager',
			' robot_param_node:=sim_robot_state_publisher'
		]),
		value_type=str
	)
	sim_time = {'use_sim_time': True}
	legs = LaunchConfiguration('legs').perform(context)
	names = [
		'leg_trajectory' if legs == 'trajectory' and n == 'sim_leg_position'
		else n for n in CONTROLLERS
	]
	rsp = Node(
		package='robot_state_publisher',
		executable='robot_state_publisher',
		name='sim_robot_state_publisher',
		parameters=[{'robot_description': robot_description}, sim_time],
		remappings=[
			('/joint_states', '/sim_joint_state_broadcaster/joint_states'),
			('/tf', '/sim/tf_unused'), ('/tf_static', '/sim/tf_static_unused'),
		],
	)
	# 이름은 노드별 remap으로만 바꾼다. launch의 name=은 전역 `__node:=`라 같은
	# 프로세스 안의 제어기 노드들까지 sim_controller_manager로 바뀌어
	# sim_controllers.yaml의 제어기 절(joints 등)을 못 읽는다 (실험-0026 Isaac 절)
	control = Node(
		package='controller_manager',
		executable='ros2_control_node',
		output='screen',
		ros_arguments=[
			'-r', 'controller_manager:__node:=sim_controller_manager'
		],
		parameters=[controllers, {
			'robot_description': robot_description, 'update_rate': UPDATE_RATE
		}, sim_time],
	)
	services = Node(
		package='rospider_isaac',
		executable='isaac_services_node',
		name='sim_services_node',
		output='screen',
		parameters=[sim_time],
	)
	spawners = [
		Node(
			package='controller_manager',
			executable='spawner',
			arguments=[name, '--controller-manager', '/sim_controller_manager'],
		) for name in names
	]
	return [
		rsp, control, services,
		TimerAction(period=SPAWN_DELAY, actions=spawners),
	]


def generate_launch_description() -> LaunchDescription:
	"""인자 + setup."""
	return LaunchDescription([
		DeclareLaunchArgument('legs', default_value='board'),
		OpaqueFunction(function=setup),
	])
