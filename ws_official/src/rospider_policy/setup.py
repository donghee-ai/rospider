"""rospider_policy 패키지 설치 설정."""
import os
from glob import glob

from setuptools import setup

package_name = 'rospider_policy'


def share(folder: str) -> str:
	"""install 공간의 share/rospider_policy/<folder> 경로."""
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
		(share('config'), glob('config/*.yaml')),
		(share('launch'), glob('launch/*.py')),
	],
	install_requires=['setuptools'],
	zip_safe=True,
	maintainer='RobosEasy',
	maintainer_email='danny20049090@gmail.com',
	description='강화학습 보행 정책(ONNX) 실행 노드',
	license='Proprietary',
	entry_points={
		'console_scripts': [
			'policy_runner = rospider_policy.policy_runner:main',
		],
	},
)
