"""rospider_sim_client 패키지 설치 설정."""
from setuptools import find_packages, setup

package_name = 'rospider_sim_client'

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
	],
	install_requires=['setuptools'],
	zip_safe=True,
	maintainer='RobosEasy',
	maintainer_email='danny20049090@gmail.com',
	description='ROSpider 시뮬 참값·순간이동·파지 보조 클라이언트',
	license='Proprietary',
	entry_points={'console_scripts': []},
)
