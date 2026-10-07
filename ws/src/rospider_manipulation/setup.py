"""rospider_manipulation 패키지 설치 설정."""
from setuptools import find_packages, setup

package_name = 'rospider_manipulation'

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
	description='ROSpider 팔: IK(해석해 + URDF 순기구학 보정), 블록 집기·놓기·밀기 노드',
	license='Proprietary',
	entry_points={
		'console_scripts':
			[
				# {실행이름} = {모듈경로}:{함수명}
				'arm_pick_node = rospider_manipulation.arm_pick_node:main',
				'pick_server = rospider_manipulation.pick_server:main',
			],
	},
)
