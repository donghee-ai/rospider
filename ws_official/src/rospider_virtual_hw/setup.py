"""rospider_virtual_hw 패키지 설치 설정."""
import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'rospider_virtual_hw'


def share(folder: str) -> str:
	"""install 공간의 share/rospider_virtual_hw/<folder> 경로."""
	return os.path.join('share', package_name, folder)


setup(
	name=package_name,
	version='0.1.0',
	packages=find_packages(exclude=['test']),
	# 파이썬이 뜰 때 읽히는 모듈 — 환경변수가 있을 때만 import를 가로챈다 (so_hook)
	py_modules=['sitecustomize'],
	data_files=[
		(
			'share/ament_index/resource_index/packages',
			['resource/' + package_name]
		),
		('share/' + package_name, ['package.xml']),
		(share('config'), glob('config/*.yaml')),
		(share('launch'), glob('launch/*.py')),
		(share('tools'), glob('tools/*.py')),
		(share('worlds'), glob('worlds/*.sdf')),
	],
	install_requires=['setuptools'],
	zip_safe=True,
	maintainer='RobosEasy',
	maintainer_email='danny20049090@gmail.com',
	description='공식 스택용 가상 하드웨어 (보드·LD19·Aurora930 대역, .so 원격 실행)',
	license='Proprietary',
	entry_points={
		'console_scripts': [
			'ld19_sim = rospider_virtual_hw.ld19_sim:main',
			'aurora_sim = rospider_virtual_hw.aurora_sim:main',
		],
	},
)
