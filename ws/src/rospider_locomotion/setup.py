"""rospider_locomotion 패키지 설치 설정."""
import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'rospider_locomotion'


def share(folder: str) -> str:
	"""install 공간의 share/rospider_locomotion/<folder> 경로."""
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
		(share('config'), glob('config/*.yaml')),
		(share('tools'), glob('tools/*.py')),
	],
	install_requires=['setuptools'],
	zip_safe=True,
	maintainer='RobosEasy',
	maintainer_email='danny20049090@gmail.com',
	description=(
		'ROSpider 보행: /cmd_vel → 다리 18축 (공식 kinematics.so IK 서버), '
		'WASD 조종'
	),
	license='Proprietary',
	entry_points={
		'console_scripts':
			[
				# {실행이름} = {모듈경로}:{함수명}
				'gait_node = rospider_locomotion.gait_node:main',
				'teleop_wasd_node = rospider_locomotion.teleop_wasd_node:main',
			],
	},
)
