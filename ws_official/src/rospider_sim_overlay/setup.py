"""rospider_sim_overlay 패키지 설치 설정."""
import os
from glob import glob

from setuptools import setup

package_name = 'rospider_sim_overlay'

setup(
	name=package_name,
	version='0.1.0',
	packages=[package_name],
	data_files=[
		(
			'share/ament_index/resource_index/packages',
			['resource/' + package_name]
		),
		('share/' + package_name, ['package.xml']),
		(
			os.path.join('share', package_name, 'config'),
			glob('config/*.yaml') + glob('config/*.lua')
		),
		(os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
	],
	install_requires=['setuptools'],
	zip_safe=True,
	maintainer='RobosEasy',
	maintainer_email='danny20049090@gmail.com',
	description='공식 스택 위 시뮬 덧씌우기 (오도메트리·EKF·Cartographer)',
	license='Proprietary',
	entry_points={
		'console_scripts': [
			'leg_odometry = rospider_sim_overlay.leg_odometry:main',
			'cmd_vel_relay = rospider_sim_overlay.cmd_vel_relay:main',
		],
	},
)
