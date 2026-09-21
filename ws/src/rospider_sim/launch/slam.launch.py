#!/usr/bin/env python3
"""SLAM으로 지도를 만든다. 공식과 같은 slam_toolbox 구성이다.

    /scan + TF(odom→base_footprint) ─→ sync_slam_toolbox_node ─→ /map + TF(map→odom)

먼저 `localization.launch.py`가 떠 있어야 한다. SLAM은 오도메트리를 직접 만들지 않고,
EKF가 내는 odom→base_footprint TF 위에서 지도를 맞춘다.

파라미터는 공식 `slam/config/slam.yaml` 그대로이고 `use_sim_time`만 켰다.

**공식 런치를 그대로 옮기면 안 된다.** Jazzy의 slam_toolbox는 lifecycle 노드라
`Node`로 띄우면 `unconfigured` 상태로 가만히 있는다 — 토픽도 지도도 안 만든다.
로그도 안 나와서 멈춘 것처럼 보인다. 그래서 `LifecycleNode`로 띄우고
configure → activate 전이를 직접 쏜다 (slam_toolbox 자체 런치 파일과 같은 방식).

    ros2 launch rospider_sim slam.launch.py

지도 저장:
    ros2 run nav2_map_server map_saver_cli -f ~/ws/map
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.conditions import IfCondition
from launch.events import matches_action
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition


def generate_launch_description():
    share = get_package_share_directory('rospider_sim')
    use_sim_time = LaunchConfiguration('use_sim_time')
    rviz = LaunchConfiguration('rviz')

    slam = LifecycleNode(
        package='slam_toolbox',
        executable='sync_slam_toolbox_node',
        name='slam_toolbox',
        namespace='',
        output='screen',
        parameters=[os.path.join(share, 'config', 'slam.yaml'),
                    {'use_sim_time': use_sim_time, 'use_lifecycle_manager': False}],
    )

    configure = EmitEvent(event=ChangeState(
        lifecycle_node_matcher=matches_action(slam),
        transition_id=Transition.TRANSITION_CONFIGURE))

    activate = RegisterEventHandler(OnStateTransition(
        target_lifecycle_node=slam, start_state='configuring', goal_state='inactive',
        entities=[EmitEvent(event=ChangeState(
            lifecycle_node_matcher=matches_action(slam),
            transition_id=Transition.TRANSITION_ACTIVATE))]))

    rviz_node = Node(
        package='rviz2', executable='rviz2', name='rviz2',
        arguments=['-d', os.path.join(share, 'rviz', 'sim.rviz')],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(rviz),
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='false',
                              description='RViz도 함께 띄울지. 이미 떠 있으면 false'),
        slam,
        configure,
        activate,
        rviz_node,
    ])
