"""rospider_perception 패키지 설치 설정."""
from setuptools import find_packages, setup

package_name = 'rospider_perception'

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
	description='ROSpider 인식: 팔 카메라 컬러 영상으로 블록·빨간 네모 찾기',
	license='Proprietary',
	entry_points={
		'console_scripts':
			[
				# {실행이름} = {모듈경로}:{함수명}
				'block_finder = rospider_perception.block_finder:main',
				'block_finder_node ='
				' rospider_perception.block_finder_node:main',
				'stair_finder_node ='
				' rospider_perception.stair_finder_node:main',
				'stair_approach ='
				' rospider_perception.stair_approach:main',
				'camera_calibration_check ='
				' rospider_perception.camera_calibration_check:main',
			],
	},
)
