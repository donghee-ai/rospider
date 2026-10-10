"""ROSpider 시뮬을 한 줄로 띄운다 — 백엔드만 고르면 나머지는 같다.

    ros2 launch rospider_bringup sim.launch.py          # Gazebo, 방, 위치 추정
    ros2 launch rospider_bringup sim.launch.py world:=tb3_house mode:=slam
    ros2 launch rospider_bringup sim.launch.py mode:=nav map:=<지도.yaml>
    ros2 launch rospider_bringup sim.launch.py backend:=isaac
        # Isaac 앱을 먼저 띄운다 (rospider_isaac tools/isaac_sim.sh start)

인자:
    backend:=gazebo|isaac   시뮬레이터 (백엔드 계약은 README)
    world:=room|empty|terrain|tb3_house|aws_small_house 또는 .sdf 경로 (Gazebo만)
    mode:=none|odom|slam|nav   none = 시뮬+보행, odom = + 위치 추정(EKF) (기본),
                               slam = + SLAM, nav = + 지도·AMCL·Nav2
    mapper:=toolbox|cartographer  mode:=slam일 때 SLAM (기본 toolbox = 공식과 같은
                            slam_toolbox, cartographer는 실험-0022). 이름이 `slam`이
                            아닌 것은 Nav2 bringup의 `slam`(true/false) 인자와 겹쳐서다
    gui:=true|false         Gazebo 창
    rviz:=true|false        RViz
    map:=<yaml>             mode:=nav일 때 지도
                            (기본: rospider_navigation maps/room.yaml)
    nav_params:=<yaml>      mode:=nav일 때 Nav2 설정 (기본: nav2_legged.yaml)
    x:= y:= yaw:=           스폰 자리 (Gazebo, 기본 0). tb3_house는 x:=-1.0 y:=0.45

보행 IK 서버(`rospider-ik` 컨테이너, `docker compose up -d ik`)가 떠 있어야 걷는다.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.actions import (
	DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

MODES = ('none', 'odom', 'slam', 'nav')
MAPPERS = {
	'toolbox': 'slam.launch.py', 'cartographer': 'cartographer.launch.py'
}


def world_path(world: str) -> str:
	"""월드 이름 → Gazebo SDF 경로 (경로면 그대로)."""
	if os.sep in world or world.endswith('.sdf'):
		return world
	share = get_package_share_directory('rospider_gazebo')
	name = world if world.startswith('rospider_') else f'rospider_{world}'
	for candidate in (name, world):
		path = os.path.join(share, 'worlds', f'{candidate}.sdf')
		if os.path.exists(path):
			return path
	raise RuntimeError(f'월드가 없다: {world} (share/rospider_gazebo/worlds)')


def include(
	package: str, launch: str, **arguments: str
) -> IncludeLaunchDescription:
	"""다른 패키지 launch 하나를 인자와 함께 포함한다."""
	path = os.path.join(get_package_share_directory(package), 'launch', launch)
	return IncludeLaunchDescription(
		PythonLaunchDescriptionSource(path), launch_arguments=arguments.items()
	)


def setup(context: LaunchContext) -> list:
	"""인자를 읽어 백엔드·보행·위치 추정·지도·주행을 고른다."""
	get = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
	backend, mode, rviz = get('backend'), get('mode'), get('rviz')
	if mode not in MODES:
		raise RuntimeError(f'mode는 {MODES} 중 하나: {mode}')
	actions = []
	if backend == 'gazebo':
		actions.append(include(
			'rospider_gazebo', 'gazebo.launch.py',
			world=world_path(get('world')), gui=get('gui'),
			x=get('x'), y=get('y'), yaw=get('yaw')
		))
	elif backend == 'isaac':
		actions.append(include('rospider_isaac', 'isaac_control.launch.py'))
	else:
		raise RuntimeError(f'backend는 gazebo 또는 isaac: {backend}')
	config = os.path.join(
		get_package_share_directory('rospider_locomotion'), 'config'
	)
	# 백엔드마다 미끄러짐이 달라 다리 오도메트리 배율만 덮어쓴다
	gait_files = [os.path.join(config, 'gait.yaml')]
	if backend == 'isaac':
		gait_files.append(os.path.join(config, 'gait_isaac.yaml'))
	actions.append(Node(
		package='rospider_locomotion',
		executable='gait_node',
		output='screen',
		parameters=[*gait_files, {'use_sim_time': True}],
	))
	if mode in ('odom', 'slam', 'nav'):
		actions.append(include(
			'rospider_navigation', 'localization.launch.py',
			use_sim_time='true', rviz=rviz
		))
	if mode == 'slam':
		mapper = get('mapper')
		if mapper not in MAPPERS:
			raise ValueError(f'mapper:={mapper} — {", ".join(MAPPERS)} 중 하나')
		actions.append(include(
			'rospider_navigation', MAPPERS[mapper], use_sim_time='true'
		))
	if mode == 'nav':
		extra = {'params': get('nav_params')} if get('nav_params') else {}
		actions.append(include(
			'rospider_navigation', 'navigation.launch.py', map=get('map'),
			**extra
		))
	return actions


def generate_launch_description() -> LaunchDescription:
	"""인자 선언 + 고르기."""
	default_map = os.path.join(
		get_package_share_directory('rospider_navigation'), 'maps', 'room.yaml'
	)
	return LaunchDescription([
		DeclareLaunchArgument('backend', default_value='gazebo'),
		DeclareLaunchArgument('world', default_value='room'),
		DeclareLaunchArgument('mode', default_value='odom'),
		DeclareLaunchArgument('mapper', default_value='toolbox'),
		DeclareLaunchArgument('gui', default_value='false'),
		DeclareLaunchArgument('rviz', default_value='false'),
		DeclareLaunchArgument('map', default_value=default_map),
		DeclareLaunchArgument('nav_params', default_value=''),
		# 스폰 자리 (Gazebo). odom·SLAM 지도 원점이 여기다
		DeclareLaunchArgument('x', default_value='0.0'),
		DeclareLaunchArgument('y', default_value='0.0'),
		DeclareLaunchArgument('yaw', default_value='0.0'),
		OpaqueFunction(function=setup),
	])
