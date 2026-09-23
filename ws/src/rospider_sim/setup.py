"""rospider_sim 패키지 설치 설정."""
import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'rospider_sim'


def share(folder: str) -> str:
    """install 공간의 share/rospider_sim/<folder> 경로."""
    return os.path.join('share', package_name, folder)


setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # launch / config 등을 install 공간으로 복사 (새 파일을 넣으면 확인)
        (share('config'), glob('config/*.yaml')),
        (share('launch'), glob('launch/*.launch.py')),
        (share('urdf'), glob('urdf/*.xacro')),
        (share('worlds'), glob('worlds/*.sdf')),
        (share('rviz'), glob('rviz/*.rviz')),
        (share('tools'), glob('tools/*.py')),
        (share('maps'), glob('maps/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='RobosEasy',
    maintainer_email='danny20049090@gmail.com',
    description='ROSpider 시뮬레이션: Gazebo·MuJoCo·Isaac Sim 도구와 노드',
    license='Proprietary',
    entry_points={
        'console_scripts': [
            # {실행이름} = {모듈경로}:{함수명}
            'gait_node = rospider_sim.gait_node:main',
            'teleop_wasd_node = rospider_sim.teleop_wasd_node:main',
            'arm_pick_node = rospider_sim.arm_pick_node:main',
        ],
    },
)
