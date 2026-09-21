"""ROSpider를 Gazebo(Harmonic)에 띄운다.

    ros2 launch rospider_sim gazebo.launch.py

인자:
    world:=<path.sdf>    띄울 월드 (기본: worlds/rospider_empty.sdf)
    gui:=false           Gazebo 창 없이 (headless)
    verbosity:=4         Gazebo 로그 자세히 (플러그인 문제 볼 때)
    z:=0.20              스폰 높이 (m)

다리 보행은 여기 없다. 공식 보행 코드가 aarch64 전용 바이너리라 PC에서 못 돈다.
서 있는 자세로 스폰해 센서와 팔을 검증하는 것까지가 이 launch의 범위다.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, RegisterEventHandler
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = get_package_share_directory('rospider_sim')
    xacro_file = os.path.join(pkg, 'urdf', 'rospider_gazebo.urdf.xacro')
    bridge_config = os.path.join(pkg, 'config', 'gz_bridge.yaml')
    default_world = os.path.join(pkg, 'worlds', 'rospider_empty.sdf')

    world = LaunchConfiguration('world')
    verbosity = LaunchConfiguration('verbosity')
    gui = LaunchConfiguration('gui')
    spawn_z = LaunchConfiguration('z')

    robot_description = ParameterValue(
        Command(['xacro ', xacro_file]), value_type=str)

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])),
        launch_arguments={'gz_args': ['-r -v', verbosity, ' ', world]}.items(),
        condition=IfCondition(gui),
    )
    gz_sim_headless = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])),
        launch_arguments={'gz_args': ['-r -s -v', verbosity, ' ', world]}.items(),
        condition=UnlessCondition(gui),
    )

    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
    )

    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=['-topic', 'robot_description', '-name', 'rospider', '-z', spawn_z],
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        output='screen',
        parameters=[{'config_file': bridge_config, 'use_sim_time': True}],
    )

    # 컨트롤러는 로봇이 스폰된 뒤에 올린다
    def spawner(name):
        return Node(package='controller_manager', executable='spawner',
                    arguments=[name, '--controller-manager', '/controller_manager'],
                    output='screen')

    after_spawn = RegisterEventHandler(OnProcessExit(
        target_action=spawn,
        on_exit=[spawner('joint_state_broadcaster'),
                 spawner('leg_controller'),
                 spawner('arm_controller'),
                 spawner('gripper_controller')],
    ))

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=default_world),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('z', default_value='0.20'),
        DeclareLaunchArgument('verbosity', default_value='1'),
        gz_sim,
        gz_sim_headless,
        rsp,
        bridge,
        spawn,
        after_spawn,
    ])
