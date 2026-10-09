"""rospider_isaac 패키지 설치 설정."""
import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'rospider_isaac'


def share(folder: str) -> str:
	"""install 공간의 share/rospider_isaac/<folder> 경로."""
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
		(share('config'), glob('config/*.yaml')),
		(share('tools'), glob('tools/*')),
	],
	install_requires=['setuptools'],
	zip_safe=True,
	maintainer='RobosEasy',
	maintainer_email='danny20049090@gmail.com',
	description=(
		'ROSpider Isaac Sim 6.1 백엔드: URDF→USD 변환, Isaac '
		'브리지(관절·센서·카메라·참값·파지 보조), 실행 스크립트'
	),
	license='Proprietary',
	entry_points={
		'console_scripts':
			[
				# {실행이름} = {모듈경로}:{함수명}
				'isaac_services_node ='
				' rospider_isaac.isaac_services_node:main',
			],
	},
)
