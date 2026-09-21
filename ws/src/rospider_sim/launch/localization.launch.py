#!/usr/bin/env python3
"""상태 추정을 띄운다. 공식과 같은 구성이다.

    /scan ─→ rf2o_laser_odometry ─/odom_rf2o→ ┐
                                              ├─ ekf_node ─→ /odom + TF(odom→base_footprint)
    /imu ────────────────────────────────────┘

공식(`driver/controller/launch/controller.launch.py`)이 하는 일과 같고, 두 가지만 다르다.

1. **IMU 필터를 안 쓴다.** 실기체는 원시 IMU라 `imu_filter_madgwick`으로 자세를 만들어야
   하지만, Gazebo IMU는 자세(orientation)를 직접 준다. 한 단계 줄어든다
2. `use_sim_time`이 켜져 있다

rf2o 파라미터는 공식 launch 값 그대로다 (5Hz, publish_tf=false — TF는 EKF가 낸다).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('rospider_sim')
    use_sim_time = LaunchConfiguration('use_sim_time')
    rviz = LaunchConfiguration('rviz')

    rf2o = Node(
        package='rf2o_laser_odometry',
        executable='rf2o_laser_odometry_node',
        name='rf2o_laser_odometry',
        parameters=[{
            'laser_scan_topic': '/scan',
            'odom_topic': '/odom_rf2o',
            # TF는 EKF만 낸다. 둘 다 내면 odom→base_footprint가 두 벌이 되어 TF가 깨진다
            'publish_tf': False,
            'base_frame_id': 'base_footprint',
            'odom_frame_id': 'odom',
            'init_pose_from_topic': '',
            'freq': 5.0,
            'verbose': False,
            'use_sim_time': use_sim_time,
        }],
    )

    ekf = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[os.path.join(share, 'config', 'ekf.yaml'),
                    {'use_sim_time': use_sim_time}],
        # 공식과 같은 이름으로 낸다. robot_localization의 기본 출력은 odometry/filtered다
        remappings=[('odometry/filtered', 'odom')],
    )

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
        DeclareLaunchArgument('rviz', default_value='true', description='RViz도 함께 띄울지'),
        rf2o,
        ekf,
        rviz_node,
    ])
