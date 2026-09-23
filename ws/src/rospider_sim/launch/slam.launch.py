#!/usr/bin/env python3
"""SLAM으로 지도를 만든다. 공식과 같은 slam_toolbox 구성이다.

    /scan + TF(odom→base_footprint) ─→ sync_slam_toolbox_node
                                      ─→ /map + TF(map→odom)

먼저 `localization.launch.py`가 떠 있어야 한다. SLAM은 오도메트리를 직접
만들지 않고, EKF가 내는 odom→base_footprint TF 위에서 지도를 맞춘다.

파라미터는 공식 `slam/config/slam.yaml` 그대로이고 `use_sim_time`만 켰다.

**배포판마다 띄우는 방법이 다르다.**

| 배포판 | slam_toolbox | 띄우는 법 |
| --- | --- | --- |
| Humble (22.04, 실기체) | 일반 노드 | `Node`로 그냥 띄운다 |
| Jazzy (24.04) | **lifecycle 노드** | `LifecycleNode` + configure·activate 전이 |

Jazzy에서 `Node`로 띄우면 `unconfigured`로 가만히 있는다 — 토픽도 지도도
오류도 없다.
`lifecycle:=true`로 고른다. 기본값은 Humble 기준이다.

    ros2 launch rospider_sim slam.launch.py

지도 저장:
    ros2 run nav2_map_server map_saver_cli -f ~/ws/map
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent,
                            RegisterEventHandler)
from launch.conditions import IfCondition, UnlessCondition
from launch.events import matches_action
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition


def generate_launch_description() -> LaunchDescription:
    """slam_toolbox(·RViz)를 올린다. Humble은 일반 노드, Jazzy는 lifecycle."""
    share = get_package_share_directory('rospider_sim')
    use_sim_time = LaunchConfiguration('use_sim_time')
    rviz = LaunchConfiguration('rviz')
    lifecycle = LaunchConfiguration('lifecycle')

    params = [
        os.path.join(share, 'config', 'slam.yaml'),
        {'use_sim_time': use_sim_time},
    ]

    # Humble: 일반 노드
    slam_plain = Node(
        package='slam_toolbox',
        executable='sync_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=params,
        condition=UnlessCondition(lifecycle),
    )

    # Jazzy: lifecycle 노드 + 전이
    slam = LifecycleNode(
        package='slam_toolbox',
        executable='sync_slam_toolbox_node',
        name='slam_toolbox',
        namespace='',
        output='screen',
        parameters=params + [{'use_lifecycle_manager': False}],
        condition=IfCondition(lifecycle),
    )

    configure = EmitEvent(event=ChangeState(
        lifecycle_node_matcher=matches_action(slam),
        transition_id=Transition.TRANSITION_CONFIGURE),
        condition=IfCondition(lifecycle))

    activate = RegisterEventHandler(
        OnStateTransition(
            target_lifecycle_node=slam,
            start_state='configuring',
            goal_state='inactive',
            entities=[
                EmitEvent(event=ChangeState(
                    lifecycle_node_matcher=matches_action(slam),
                    transition_id=Transition.TRANSITION_ACTIVATE))
            ]))

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', os.path.join(share, 'rviz', 'sim.rviz')],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(rviz),
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('lifecycle', default_value='false',
                              description='Jazzy면 true. Humble은 false (기본)'),
        DeclareLaunchArgument(
            'rviz',
            default_value='false',
            description='RViz도 함께 띄울지. 이미 떠 있으면 false'),
        slam_plain,
        slam,
        configure,
        activate,
        rviz_node,
    ])
