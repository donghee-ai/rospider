"""rospider_bringup 패키지 설치 설정."""
import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'rospider_bringup'


def share(folder: str) -> str:
	"""install 공간의 share/rospider_bringup/<folder> 경로."""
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
	],
	install_requires=['setuptools'],
	zip_safe=True,
	maintainer='RobosEasy',
	maintainer_email='danny20049090@gmail.com',
	description=(
		'ROSpider 전체 기동: backend:=gazebo|isaac 한 줄로 시뮬·보행·위치 '
		'추정·지도·주행, 백엔드 계약 점검'
	),
	license='Proprietary',
	entry_points={
		'console_scripts':
			[
				# {실행이름} = {모듈경로}:{함수명}
				'contract_check = rospider_bringup.contract_check:main',
			],
	},
)
