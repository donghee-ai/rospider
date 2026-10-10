"""rospider_navigation 패키지 설치 설정."""
import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'rospider_navigation'


def share(folder: str) -> str:
	"""install 공간의 share/rospider_navigation/<folder> 경로."""
	return os.path.join('share', package_name, folder)


setup(
	name=package_name,
	version='0.1.0',
	packages=find_packages(exclude=['test']),
	data_files=[
		(
			'share/ament_index/resource_index/packages',
			['resource/' + package_name]
		),
		('share/' + package_name, ['package.xml']),
		(share('launch'), glob('launch/*.launch.py')),
		(share('config'), glob('config/*.yaml') + glob('config/*.lua')),
		(share('maps'), glob('maps/*')),
		(share('routes'), glob('routes/*.yaml')),
		(share('rviz'), glob('rviz/*.rviz')),
	],
	install_requires=['setuptools'],
	zip_safe=True,
	maintainer='RobosEasy',
	maintainer_email='danny20049090@gmail.com',
	description=(
		'ROSpider 위치 추정·지도·자율주행: 라이다 필터, EKF, slam_toolbox, Nav2 설정과 '
		'launch, 점검 도구'
	),
	license='Proprietary',
	entry_points={
		'console_scripts':
			[
				# {실행이름} = {모듈경로}:{함수명}
				'odom_check = rospider_navigation.odom_check:main',
				'map_check = rospider_navigation.map_check:main',
				'route_drive = rospider_navigation.route_drive:main',
				'nav_check = rospider_navigation.nav_check:main',
				'scan_level_node = rospider_navigation.scan_level_node:main',
			],
	},
)
