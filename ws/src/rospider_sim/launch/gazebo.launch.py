"""ROSpider를 Gazebo(Fortress)에 띄운다.

    ros2 launch rospider_sim gazebo.launch.py

인자:
    world:=<path.sdf>    띄울 월드 (기본: worlds/rospider_empty.sdf)
    gui:=false           Gazebo 창 없이 (headless)
    verbosity:=4         Gazebo 로그 자세히 (플러그인 문제 볼 때)
    z:=0.20              스폰 높이 (m)

보행은 별도다 (`gait_node` + ARM64 IK 서버). 여기서는 스폰·센서·컨트롤러까지
올린다.

**Fortress 기준이다.** Harmonic과 다른 점:
- 월드 플러그인 이름이 `ignition-gazebo-*` (worlds/*.sdf)
- 브리지가 YAML 설정 파일을 못 읽는다. 토픽을 인자로 나열한다 (아래 *_bridge)
"""
import os
from typing import Final

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription, RegisterEventHandler,
                            TimerAction)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (Command, LaunchConfiguration,
                                  PathJoinSubstitution)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

# 방 월드의 젠가 블록 (worlds/rospider_room.sdf, urdf의 파지 보조와 같은 이름)
JENGA_BLOCKS: Final[tuple[str, ...]] = ('jenga_0', 'jenga_1', 'jenga_2')
# 파지 보조 토픽 (우리가 만든 것이라 /rospider/ 아래)
TOPIC_GRASP: Final[str] = '/rospider/{block}/{action}'
# 스폰 직후 파지 보조를 푸는 시점 [s]
RELEASE_DELAYS: Final[tuple[float, ...]] = (3.0, 8.0)


def bridge_arg(topic: str, ros_type: str, gz_type: str, way: str = '[') -> str:
    """ros_gz_bridge 인자 한 줄을 만든다.

    Args:
        topic: 토픽 이름.
        ros_type: ROS 메시지 타입 (예: sensor_msgs/msg/Imu).
        gz_type: Gazebo 메시지 타입 (예: ignition.msgs.IMU).
        way: '[' 면 gz → ROS, ']' 면 ROS → gz.

    Returns:
        `토픽@ROS타입[gz타입` 형식 문자열.
    """
    return f'{topic}@{ros_type}{way}{gz_type}'


def generate_launch_description() -> LaunchDescription:
    """Gazebo 서버·로봇 스폰·브리지·컨트롤러를 올린다."""
    pkg = get_package_share_directory('rospider_sim')
    xacro_file = os.path.join(pkg, 'urdf', 'rospider_gazebo.urdf.xacro')
    default_world = os.path.join(pkg, 'worlds', 'rospider_empty.sdf')

    world = LaunchConfiguration('world')
    verbosity = LaunchConfiguration('verbosity')
    gui = LaunchConfiguration('gui')
    spawn_z = LaunchConfiguration('z')

    # 충돌 형상을 단순 도형으로 바꿔서 넘긴다. 원본 메시(삼각형 158만)를 그대로
    # 쓰면 물리 솔버가 갈려서 실시간의 0.03%까지 떨어진다 (5-막힌것/이슈-0001).
    simplify = os.path.join(pkg, 'tools', 'make_sim_urdf.py')
    robot_description = ParameterValue(
        Command(['python3 ', simplify, ' ', xacro_file]), value_type=str)

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])),
        launch_arguments={'gz_args': ['-r -v', verbosity, ' ', world]}.items(),
        condition=IfCondition(gui),
    )
    gz_sim_headless = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])),
        launch_arguments={
            'gz_args': ['-r -s -v', verbosity, ' ', world]
        }.items(),
        condition=UnlessCondition(gui),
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

    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=[
            '-topic', 'robot_description', '-name', 'rospider', '-z', spawn_z
        ],
    )

    # 브리지를 둘로 나눈다. 한 노드에 몰면 640x480 포인트클라우드가 그 노드를
    # 막아 라이다·IMU가 10분의 1 속도로 떨어진다 (Harmonic의 lazy 옵션이
    # Fortress엔 없다). 토픽 이름은 실기체 드라이버와 같다 (규칙.md 3부 예외)
    sensor_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='sensor_bridge',
        output='screen',
        parameters=[{'use_sim_time': True}],
        arguments=[
            bridge_arg('/clock', 'rosgraph_msgs/msg/Clock',
                       'ignition.msgs.Clock'),
            bridge_arg('/scan_raw', 'sensor_msgs/msg/LaserScan',
                       'ignition.msgs.LaserScan'),
            bridge_arg('/imu_corrected', 'sensor_msgs/msg/Imu',
                       'ignition.msgs.IMU'),
        ],
    )

    camera_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='camera_bridge',
        output='screen',
        parameters=[{'use_sim_time': True}],
        arguments=[
            bridge_arg('/depth_cam/image', 'sensor_msgs/msg/Image',
                       'ignition.msgs.Image'),
            bridge_arg('/depth_cam/camera_info', 'sensor_msgs/msg/CameraInfo',
                       'ignition.msgs.CameraInfo'),
            bridge_arg('/depth_cam/depth_image', 'sensor_msgs/msg/Image',
                       'ignition.msgs.Image'),
            bridge_arg('/depth_cam/points', 'sensor_msgs/msg/PointCloud2',
                       'ignition.msgs.PointCloudPacked'),
        ],
        # 실기체와 같은 이름으로 맞춘다
        remappings=[
            ('/depth_cam/image', '/depth_cam/rgb/image_raw'),
            ('/depth_cam/camera_info', '/depth_cam/rgb/camera_info'),
            ('/depth_cam/depth_image', '/depth_cam/depth/image_raw'),
            ('/depth_cam/points', '/depth_cam/depth/points'),
        ],
    )

    # 파지 보조 토픽 (ROS → gz). 블록마다 붙이기·풀기 두 개
    grasp_topics = [
        bridge_arg(TOPIC_GRASP.format(block=block, action=action),
                   'std_msgs/msg/Empty', 'ignition.msgs.Empty', way=']')
        for block in JENGA_BLOCKS for action in ('attach', 'detach')
    ]
    grasp_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='grasp_bridge',
        output='screen',
        arguments=grasp_topics,
    )

    def spawner(name: str) -> Node:
        """컨트롤러 하나를 올리는 spawner. 로봇이 스폰된 뒤에 돌린다."""
        return Node(
            package='controller_manager',
            executable='spawner',
            arguments=[name, '--controller-manager', '/controller_manager'],
            output='screen')

    # DetachableJoint는 로드 직후 **붙은 상태로** 시작한다. 그대로 두면 블록
    # 셋이 손목에 용접된 채 로봇과 함께 끌려가고 (1분에 4 cm, 한쪽 끝이 6 mm
    # 들린 채), 로봇은 블록에 매달려 5.6 mm 들려 있었다.
    # 스폰 직후 전부 푼다. 스폰이 끝난 순간에는 플러그인이 아직 구독 전이라
    # 메시지가 사라진다 — 3초·8초 뒤 두 번 보낸다 (이미 풀린 것을 또 풀어도
    # 해가 없다)
    release_blocks = [
        TimerAction(period=delay, actions=[
            ExecuteProcess(cmd=[
                'ign', 'topic', '-t',
                TOPIC_GRASP.format(block=block, action='detach'), '-m',
                'ignition.msgs.Empty', '-p', ' '
            ]) for block in JENGA_BLOCKS
        ]) for delay in RELEASE_DELAYS
    ]

    after_spawn = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn,
            on_exit=release_blocks + [
                spawner('joint_state_broadcaster'),
                spawner('leg_controller'),
                spawner('arm_controller'),
                spawner('gripper_controller'),
            ],
        ),
        condition=IfCondition(LaunchConfiguration('controllers')))

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=default_world),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('z', default_value='0.20'),
        DeclareLaunchArgument('verbosity', default_value='1'),
        DeclareLaunchArgument(
            'controllers',
            default_value='true',
            description='ros2_control 컨트롤러를 올릴지. 문제 가를 때 false'),
        gz_sim,
        gz_sim_headless,
        rsp,
        sensor_bridge,
        camera_bridge,
        grasp_bridge,
        spawn,
        after_spawn,
    ])
