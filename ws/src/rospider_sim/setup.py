"""rospider_sim 패키지 설치 설정."""
import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'rospider_sim'


def share(folder: str) -> str:
	"""install 공간의 share/rospider_sim/<folder> 경로."""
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
		# 보조 도구 (MuJoCo — 보류, IK 부호 교정). 파일로 돌린다
		(share('config'), glob('config/*.yaml')),
		(share('tools'), glob('tools/*.py')),
	],
	install_requires=['setuptools'],
	zip_safe=True,
	maintainer='RobosEasy',
	maintainer_email='danny20049090@gmail.com',
	description='ROSpider 보조 도구: MuJoCo 변환·점검(보류), 공식 IK 부호 교정',
	license='Proprietary',
	entry_points={
		'console_scripts':
			[
				# 노드 없음 (보행은 rospider_locomotion, IMU는 rospider_gazebo)
			],
	},
)
