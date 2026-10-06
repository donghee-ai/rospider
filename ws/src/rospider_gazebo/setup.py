"""rospider_gazebo 패키지 설치 설정."""
import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'rospider_gazebo'


def share(folder: str) -> str:
	"""install 공간의 share/rospider_gazebo/<folder> 경로."""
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
		(share('worlds'), glob('worlds/*.sdf')),
		(share('tools'), glob('tools/*.sh')),
	],
	install_requires=['setuptools'],
	zip_safe=True,
	maintainer='RobosEasy',
	maintainer_email='danny20049090@gmail.com',
	description=(
		'ROSpider Gazebo(Fortress) 백엔드: 월드, 스폰·브리지·컨트롤러 launch, IMU '
		'평균 노드, 시뮬 서비스(참값·순간이동·파지 보조)'
	),
	license='Proprietary',
	entry_points={
		'console_scripts':
			[
				# {실행이름} = {모듈경로}:{함수명}
				'imu_lowpass_node = rospider_gazebo.imu_lowpass_node:main',
				'sim_services_node = rospider_gazebo.sim_services_node:main',
				'gz_check = rospider_gazebo.gz_check:main',
				'terrain_test = rospider_gazebo.terrain_test:main',
			],
	},
)
