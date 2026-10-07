"""rospider_task 패키지 설치 설정."""
from setuptools import find_packages, setup

package_name = 'rospider_task'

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
	description='ROSpider 작업: 젠가 3층(가지런한 더미·흩뿌린 블록), 카메라로 찾아 집기',
	license='Proprietary',
	entry_points={
		'console_scripts':
			[
				# {실행이름} = {모듈경로}:{함수명}
				'jenga_task = rospider_task.jenga_task:main',
				'scatter_task = rospider_task.scatter_task:main',
				'vision_pick = rospider_task.vision_pick:main',
				'goal_pick = rospider_task.goal_pick:main',
			],
	},
)
