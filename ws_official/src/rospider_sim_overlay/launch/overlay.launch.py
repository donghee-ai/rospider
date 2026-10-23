"""공식 스택 위에 시뮬 덧씌우기를 얹는다 (``robot.launch.py`` 다음에).

    ros2 launch rospider_virtual_hw robot.launch.py official_ekf:=false
    ros2 launch rospider_sim_overlay overlay.launch.py \
        odom:=cmd slam:=cartographer

인자
- ``odom:=cmd``: 공식 ``odom_publisher``(명령 속도 적분, 기본 꺼짐)를 시뮬 보정값으로 켜고, 공식
  EKF 노드를 rf2o 대신 그것으로 다시 띄운다 (``config/ekf_sim.yaml``). 공식 EKF는
  ``robot.launch.py official_ekf:=false``로 끈다
- ``odom:=leg``: 다리 오도메트리(``leg_odometry``, 공식 관절 상태 → 디딤 발끝)로 EKF
  (``config/ekf_leg.yaml``)
- ``slam:=cartographer``: 예전 스택의 Cartographer 2D (실험-0022) — 시스템 시각으로
- ``slam_extra:=<이름>``: 예전 스택 설정(``cartographer_2d.lua``) 뒤에
  ``config/<이름>.lua``의
  줄을 덧붙여 띄운다 (예: ``cartographer_corr`` = 실시간 상관 매칭 켬, 실험-0025). 비우면 예전 설정 그대로
  (``cartographer_imu`` = IMU를 Cartographer에 직접 넣어 중력 방향으로 세우고 바닥 빔을 높이로 자름)
- ``nav:=legged map:=<yaml>``: 표준 Nav2 + 예전 스택 ``nav2_legged.yaml``
  (RPP·AMCL Omni 등,
  실험-0011·0021·0023) + ``/cmd_vel`` → ``/controller/cmd_vel`` 중계
- ``nav:=legged_slam``: 지도 없이 길찾기만 (탐색용, ``slam:=cartographer``와 함께)

공식 파일은 그대로 읽고 우리 yaml을 그 뒤에 겹친다. 공식 노드는 시스템 시각 (use_sim_time 없음).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
	DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
	SetEnvironmentVariable
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import ReplaceString
from rospider_virtual_hw import topics


def setup(context: object) -> list:
	"""인자에 따라 덧씌우기를 고른다."""
	overlay = get_package_share_directory('rospider_sim_overlay')
	controller = get_package_share_directory('controller')
	odom = LaunchConfiguration('odom').perform(context)
	slam = LaunchConfiguration('slam').perform(context)
	actions: list = []
	if odom in ('cmd', 'leg'):
		# 공식 controller.launch.py의 EKF와 같은 노드·remap, 설정만 겹침
		ekf = Node(
			package='robot_localization',
			executable='ekf_node',
			name='ekf_filter_node',
			output='screen',
			parameters=[
				ReplaceString(
					source_file=os.path.join(controller, 'config/ekf.yaml'),
					replacements={'namespace/': ''}
				),
				os.path.join(
					overlay,
					'config/ekf_sim.yaml' if odom == 'cmd'
					else 'config/ekf_leg.yaml'
				),
			],
			remappings=[
				('odometry/filtered', 'odom'),
				('cmd_vel', 'controller/cmd_vel'),
			],
		)
		actions.append(ekf)
	if odom == 'gait':
		# 예전 스택과 같은 EKF (rospider_navigation ekf_legged.yaml:
		# 다리 오도메트리 /odom_gait + 자이로)
		navigation_cfg = get_package_share_directory('rospider_navigation')
		actions.append(Node(
			package='robot_localization',
			executable='ekf_node',
			name='ekf_filter_node',
			output='screen',
			parameters=[
				# 공식 EKF 설정 위에 예전 다리 오도메트리 설정(ekf_legged.yaml은 덧씌우기용 부분 설정)
				ReplaceString(
					source_file=os.path.join(controller, 'config/ekf.yaml'),
					replacements={'namespace/': ''}
				),
				os.path.join(navigation_cfg, 'config/ekf_legged.yaml'),
				# 공식 /imu는 벽시계 시각이라 EKF·보행 노드도 벽시계로 (시뮬 시간이면 IMU를 버린다)
				{'use_sim_time': False, 'imu0': 'imu'},
			],
			remappings=[
				('odometry/filtered', 'odom'),
				('cmd_vel', 'controller/cmd_vel'),
			],
		))
	gait = LaunchConfiguration('gait').perform(context)
	if gait == 'ours':
		# 시뮬용 보행 모드: 예전 보행 노드(궤적 직접 재생, 명령 0이면 쉼,
		# /odom_gait).
		# 월드는 sim_world.launch legs:=trajectory 로 띄워야 한다.
		# 공식 /controller/cmd_vel을 그대로 받는다
		locomotion = get_package_share_directory('rospider_locomotion')
		actions.append(Node(
			package='rospider_locomotion',
			executable='gait_node',
			name='gait_node',
			output='screen',
			parameters=[
				os.path.join(locomotion, 'config/gait.yaml'),
				# 공식 스택(벽시계)과 같은 시각. 배율 0.83·0.65는 잘린 메시 발로 잰
				# 값 — 발끝 구(ADR-0011)에선 원시 오도메트리가 참값과 같다
				# (10-16: 548 vs 555 mm)
				{
					'use_sim_time': False, 'odom_scale_x': 1.0,
					'odom_scale_y': 1.0,
				},
			],
			remappings=[
				('cmd_vel', topics.TOPIC_CMD_VEL),
				('/leg_controller/joint_trajectory',
					'/leg_trajectory/joint_trajectory'),
			],
		))
	if odom == 'cmd':
		actions += [
			# 공식 odom_publisher가 os.environ으로 읽는다 (실물 값은 미확인)
			SetEnvironmentVariable('MACHINE_TYPE', 'ROSpider'),
			Node(
				package='controller',
				executable='odom_publisher',
				name='odom_publisher',
				output='screen',
				parameters=[
					os.path.join(overlay, 'config/odom_calibrate_sim.yaml'), {
						'base_frame_id': 'base_footprint',
						'odom_frame_id': 'odom',
						'pub_odom_topic': True,
					}
				],
			),
		]
	if odom == 'leg':
		actions.append(Node(
			package='rospider_sim_overlay',
			executable='leg_odometry',
			name='leg_odometry',
			output='screen',
			parameters=[os.path.join(overlay, 'config/leg_odometry_sim.yaml')],
		))
	nav = LaunchConfiguration('nav').perform(context)
	if nav == 'legged':
		# 표준 nav2_bringup + 예전 스택 다리 로봇 설정 (공식 navigation launch는 제어기 설정을
		# 고정 파일로 읽어 덧씌울 수 없다). 출력 /cmd_vel은 공식 /controller/cmd_vel로 중계
		navigation = get_package_share_directory('rospider_navigation')
		actions += [
			IncludeLaunchDescription(
				PythonLaunchDescriptionSource(os.path.join(
					get_package_share_directory('nav2_bringup'), 'launch',
					'bringup_launch.py'
				)),
				launch_arguments={
					'map': LaunchConfiguration('map').perform(context),
					'params_file': os.path.join(
						navigation, 'config', 'nav2_legged.yaml'
					),
					'use_sim_time': 'false',
					'autostart': 'true',
					'use_composition': 'False',
					# nav2_bringup도 slam이라는 인자를 IfCondition으로 읽는다 —
					# 우리 slam(none)과 겹치지 않게 넘긴다
					# (예전 스택 slam:= → mapper:=과 같은 문제)
					'slam': 'False',
				}.items(),
			),
			Node(
				package='rospider_sim_overlay', executable='cmd_vel_relay',
				output='screen'
			),
		]
	elif nav == 'legged_slam':
		# 지도 없이 — 길찾기만 (navigation_launch.py: 위치 추정·map_server 없음).
		# 지도·map→odom은 같이 띄운 slam:=cartographer가 낸다. 탐색(explore_lite)용
		navigation = get_package_share_directory('rospider_navigation')
		actions += [
			IncludeLaunchDescription(
				PythonLaunchDescriptionSource(os.path.join(
					get_package_share_directory('nav2_bringup'), 'launch',
					'navigation_launch.py'
				)),
				launch_arguments={
					'params_file': os.path.join(
						navigation, 'config', 'nav2_legged.yaml'
					),
					'use_sim_time': 'false',
					'autostart': 'true',
					'use_composition': 'False',
				}.items(),
			),
			Node(
				package='rospider_sim_overlay', executable='cmd_vel_relay',
				output='screen'
			),
		]
	extra = LaunchConfiguration('slam_extra').perform(context)
	if extra == 'none':  # explore_run.sh 같은 스크립트가 '없음'을 이렇게 넘긴다
		extra = ''
	if slam == 'cartographer' and extra:
		actions += _cartographer_with(overlay, extra)
	elif slam == 'cartographer':
		navigation = get_package_share_directory('rospider_navigation')
		actions.append(
			IncludeLaunchDescription(
				PythonLaunchDescriptionSource(
					os.path.join(navigation, 'launch/cartographer.launch.py')
				),
				launch_arguments={'use_sim_time': 'false'}.items(),
			)
		)
	return actions


def _cartographer_with(overlay: str, extra: str) -> list:
	"""예전 스택 Cartographer 설정 + 덧붙일 줄로 설정 파일을 만들어 띄운다."""
	navigation = get_package_share_directory('rospider_navigation')
	with open(os.path.join(navigation, 'config/cartographer_2d.lua')) as f:
		base = f.read().rstrip()
	with open(os.path.join(overlay, 'config', extra + '.lua')) as f:
		more = f.read()
	if not base.endswith('return options'):
		raise RuntimeError('cartographer_2d.lua가 return options로 끝나지 않는다')
	folder = '/tmp/rospider_overlay_cartographer'
	os.makedirs(folder, exist_ok=True)
	with open(os.path.join(folder, 'cartographer_2d.lua'), 'w') as f:
		f.write(base[:-len('return options')] + more + '\nreturn options\n')
	sim_time = [{'use_sim_time': False}]
	return [
		Node(
			package='cartographer_ros', executable='cartographer_node',
			name='cartographer_node', output='screen', parameters=sim_time,
			arguments=['-configuration_directory', folder,
				'-configuration_basename', 'cartographer_2d.lua'],
		),
		Node(
			package='cartographer_ros',
			executable='cartographer_occupancy_grid_node',
			name='cartographer_occupancy_grid_node', output='screen',
			parameters=sim_time, arguments=['-resolution', '0.05'],
		),
	]


def generate_launch_description() -> LaunchDescription:
	"""인자 선언 + setup."""
	return LaunchDescription([
		DeclareLaunchArgument('odom', default_value='official'),
		DeclareLaunchArgument('gait', default_value='official'),
		DeclareLaunchArgument('slam', default_value='none'),
		DeclareLaunchArgument('slam_extra', default_value=''),
		DeclareLaunchArgument('nav', default_value='none'),
		DeclareLaunchArgument('map', default_value=''),
		OpaqueFunction(function=setup),
	])
