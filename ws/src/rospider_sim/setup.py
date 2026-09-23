import os
from glob import glob
from setuptools import setup

package_name = 'rospider_sim'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*.xacro')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.sdf')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
        (os.path.join('share', package_name, 'tools'), glob('tools/*.py')),
        (os.path.join('share', package_name, 'maps'), glob('maps/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='myeonggi team',
    maintainer_email='danny20049090@gmail.com',
    description='ROSpider simulation assets: MuJoCo conversion tools and Gazebo wrapper.',
    license='Proprietary',
    entry_points={'console_scripts': [
        'gait_node = rospider_sim.gait_node:main',
        'teleop_wasd_node = rospider_sim.teleop_wasd_node:main',
        'arm_pick_node = rospider_sim.arm_pick_node:main',
    ]},
)
