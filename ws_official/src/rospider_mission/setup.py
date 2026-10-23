"""rospider_mission 패키지 설치 설정."""
import os
from glob import glob

from setuptools import setup

package_name = 'rospider_mission'


def share(folder: str) -> str:
	"""install 공간의 share/rospider_mission/<folder> 경로."""
	return os.path.join('share', package_name, folder)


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
		(share('scenarios'), glob('scenarios/*.yaml')),
		(share('launch'), glob('launch/*.py')),
	],
	install_requires=['setuptools'],
	zip_safe=True,
	maintainer='RobosEasy',
	maintainer_email='danny20049090@gmail.com',
	description='시나리오 단계 객체 + mission_director 노드',
	license='Proprietary',
	entry_points={
		'console_scripts': [
			'mission_director = rospider_mission.mission_director:main',
		],
	},
)
