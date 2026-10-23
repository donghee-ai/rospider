"""시뮬 세계 — Gazebo(Fortress) + ROSpider 몸 + 가상 하드웨어가 쓸 시뮬 토픽.

    ros2 launch rospider_virtual_hw sim_world.launch.py
        [world:=room] [gui:=false]

공식 스택(``robot.launch.py``)보다 **먼저** 띄운다. 여기서 나오는 것은 모두
``/sim/*``·``/sim_*`` 이름이다 — 실물 로봇에는 없는 것들이다. 공식 노드는
이것을 보지 않고, 가상 하드웨어(보드·LD19·Aurora 대역)만 본다.

무엇 → 이름

- 몸의 URDF (시뮬판: 센서·ros2_control 덧붙임) → ``/sim/robot_description``,
  노드 ``sim_robot_state_publisher`` (TF는 ``/sim/tf``로 빼 둔다)
- 관절 구동 → ``/sim_controller_manager``
  + ``sim_{leg,arm,gripper}_position`` (ForwardCommand)
- 관절 실측 → ``/sim_joint_state_broadcaster/joint_states``
- 센서 원본 → ``/sim/scan``, ``/sim/imu`` (250 Hz),
  ``/sim/camera/{image,camera_info,depth_image}``
- 참값·순간이동·파지 보조 → ``/sim/ground_truth``, ``/sim/model_poses``,
  ``/sim/set_model_pose``, ``/sim/grasp_assist``
  (예전 스택의 ``sim_services_node``)

월드·센서·충돌·서보 한계는 예전 스택(ws/)의 ``rospider_gazebo``·
``rospider_sim_description``을 그대로 쓴다. 시뮬 시각(``/clock``)은 시뮬 쪽
노드만 쓴다.
"""
import os
from typing import Final

from ament_index_python.packages import (
	get_package_prefix, get_package_share_directory
)
from launch import LaunchDescription
from launch.actions import (
	AppendEnvironmentVariable, DeclareLaunchArgument, ExecuteProcess,
	IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler,
	TimerAction
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

WORLD_NAME: Final[str] = 'rospider'  # worlds/*.sdf의 <world name>
JENGA_BLOCKS: Final = tuple(f'jenga_{i}' for i in range(9))
TOPIC_GRASP: Final[str] = '/rospider/{block}/{action}'
RELEASE_DELAYS: Final[tuple[float, ...]] = (3.0, 8.0)
CONTROLLERS: Final[tuple[str, ...]] = (
	'sim_joint_state_broadcaster', 'sim_leg_position', 'sim_arm_position',
	'sim_gripper_position'
)


def bridge(topic: str, ros_type: str, gz_type: str) -> str:
	"""gz → ROS 브리지 인자 한 줄."""
	return f'{topic}@{ros_type}[{gz_type}'


def setup(context: object) -> list:
	"""인자를 읽어 노드를 만든다."""
	gazebo = get_package_share_directory('rospider_gazebo')
	world = LaunchConfiguration('world').perform(context)
	if not world.endswith('.sdf'):
		world = os.path.join(gazebo, 'worlds', f'rospider_{world}.sdf')
	gui = LaunchConfiguration('gui').perform(context) == 'true'
	x, y, z, yaw = (
		LaunchConfiguration(k).perform(context) for k in ('x', 'y', 'z', 'yaw')
	)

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
			simplify, ' ', xacro_file, ' backend:=gazebo controllers:=',
			controllers, ' controller_manager_name:=sim_controller_manager',
			' robot_param_node:=sim_robot_state_publisher'
		]),
		value_type=str
	)
	sim_time = {'use_sim_time': True}

	gz = IncludeLaunchDescription(
		PythonLaunchDescriptionSource(
			os.path.join(
				get_package_share_directory('ros_gz_sim'), 'launch',
				'gz_sim.launch.py'
			)
		),
		launch_arguments={
			'gz_args': f'-r -v 1 {"" if gui else "-s "}{world}'
		}.items(),
	)
	sim_rsp = Node(
		package='robot_state_publisher',
		executable='robot_state_publisher',
		name='sim_robot_state_publisher',
		parameters=[{'robot_description': robot_description}, sim_time],
		remappings=[
			('/tf', '/sim/tf'), ('/tf_static', '/sim/tf_static'),
			('/joint_states', '/sim/rsp_joint_states'),
			('/robot_description', '/sim/robot_description'),
		],
	)
	spawn = Node(
		package='ros_gz_sim',
		executable='create',
		arguments=[
			'-topic', '/sim/robot_description', '-name', 'rospider', '-x', x,
			'-y', y, '-z', z, '-Y', yaw
		],
	)
	# 브리지를 나눈다 — 카메라가 한 노드를 막으면 라이다·IMU가 밀린다 (예전 스택과 같은 이유)
	sensor_bridge = Node(
		package='ros_gz_bridge',
		executable='parameter_bridge',
		name='sim_sensor_bridge',
		parameters=[sim_time],
		arguments=[
			bridge('/clock', 'rosgraph_msgs/msg/Clock', 'ignition.msgs.Clock'),
			bridge('/scan_raw', 'sensor_msgs/msg/LaserScan',
				'ignition.msgs.LaserScan'),
			bridge('/imu_sim', 'sensor_msgs/msg/Imu', 'ignition.msgs.IMU'),
		],
		remappings=[('/scan_raw', '/sim/scan'), ('/imu_sim', '/sim/imu')],
	)
	camera_bridge = Node(
		package='ros_gz_bridge',
		executable='parameter_bridge',
		name='sim_camera_bridge',
		parameters=[sim_time],
		arguments=[
			bridge('/depth_cam/image', 'sensor_msgs/msg/Image',
				'ignition.msgs.Image'),
			bridge('/depth_cam/camera_info', 'sensor_msgs/msg/CameraInfo',
				'ignition.msgs.CameraInfo'),
			bridge('/depth_cam/depth_image', 'sensor_msgs/msg/Image',
				'ignition.msgs.Image'),
		],
		remappings=[
			('/depth_cam/image', '/sim/camera/image'),
			('/depth_cam/camera_info', '/sim/camera/camera_info'),
			('/depth_cam/depth_image', '/sim/camera/depth_image'),
		],
	)
	pose_bridge = Node(
		package='ros_gz_bridge',
		executable='parameter_bridge',
		name='sim_pose_bridge',
		parameters=[sim_time],
		arguments=[
			bridge(f'/world/{WORLD_NAME}/pose/info', 'tf2_msgs/msg/TFMessage',
				'ignition.msgs.Pose_V'),
			*(
				bridge(TOPIC_GRASP.format(block=b, action='state'),
					'std_msgs/msg/String', 'ignition.msgs.StringMsg')
				for b in JENGA_BLOCKS
			),
		],
		remappings=[(f'/world/{WORLD_NAME}/pose/info', '/sim/pose_info')],
	)
	sim_services = Node(
		package='rospider_gazebo',
		executable='sim_services_node',
		name='sim_services_node',
		parameters=[
			sim_time, {'world': WORLD_NAME, 'grasp_models': list(JENGA_BLOCKS)}
		],
	)
	# 손목 파지 보조(DetachableJoint)는 붙은 채 시작한다 — 스폰 직후 푼다 (예전 스택과 같다)
	release = [
		TimerAction(
			period=delay,
			actions=[
				ExecuteProcess(
					cmd=[
						'ign', 'topic', '-t',
						TOPIC_GRASP.format(block=b, action='detach'), '-m',
						'ignition.msgs.Empty', '-p', ' '
					]
				) for b in JENGA_BLOCKS
			]
		) for delay in RELEASE_DELAYS
	]
	# legs:=trajectory 면 다리를 예전 보행 노드의 궤적 제어기로 (공식 서보 보드의 다리 명령은
	# 받는 제어기가 없어 버려진다). 팔·집게는 그대로 보드 (실험-0026 시뮬용 보행 모드)
	legs = LaunchConfiguration('legs').perform(context)
	names = [
		'leg_trajectory' if legs == 'trajectory' and n == 'sim_leg_position'
		else n for n in CONTROLLERS
	]
	spawners = [
		Node(
			package='controller_manager',
			executable='spawner',
			arguments=[name, '--controller-manager', '/sim_controller_manager'],
		) for name in names
	]
	after_spawn = RegisterEventHandler(
		OnProcessExit(target_action=spawn, on_exit=release + spawners)
	)
	return [
		gz, sim_rsp, spawn, sensor_bridge, camera_bridge, pose_bridge,
		sim_services, after_spawn
	]


def generate_launch_description() -> LaunchDescription:
	"""인자 선언 + setup."""
	# 받아 둔 외부 월드 모델 (예전 스택 gazebo.launch.py와 같은 자리:
	# tools/fetch_aws_small_house.sh → ws/.gz_cache, git 밖). 없으면
	# aws_small_house 월드의 model:// 을 못 찾아 Gazebo가 안 뜬다
	aws_models = os.path.join(
		os.path.dirname(get_package_prefix('rospider_gazebo')), '..',
		'.gz_cache', 'aws-robomaker-small-house-world', 'models'
	)
	return LaunchDescription([
		AppendEnvironmentVariable(
			'IGN_GAZEBO_RESOURCE_PATH', os.path.normpath(aws_models)
		),
		DeclareLaunchArgument('world', default_value='room'),
		DeclareLaunchArgument('legs', default_value='board'),
		DeclareLaunchArgument('gui', default_value='false'),
		DeclareLaunchArgument('x', default_value='0.0'),
		DeclareLaunchArgument('y', default_value='0.0'),
		DeclareLaunchArgument('z', default_value='0.20'),
		DeclareLaunchArgument('yaw', default_value='0.0'),
		OpaqueFunction(function=setup),
	])
