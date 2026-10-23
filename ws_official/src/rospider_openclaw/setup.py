"""rospider_openclaw 패키지 설치 설정."""
import os
from glob import glob

from setuptools import setup

package_name = 'rospider_openclaw'


def share(folder: str) -> str:
	"""install 공간의 share/rospider_openclaw/<folder> 경로."""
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
		(share('web'), glob('web/*.html')),  # 콘솔 화면
	],
	install_requires=['setuptools'],
	zip_safe=True,
	maintainer='RobosEasy',
	maintainer_email='danny20049090@gmail.com',
	description='OpenClaw 에이전트 연결 (Hiwonder 스킬 이식)',
	license='Proprietary',
	entry_points={
		'console_scripts': [
			'claw_move_control = rospider_openclaw.claw_move_control:main',
			'claw_navigation_manager = '
			'rospider_openclaw.claw_navigation_manager:main',
			'semantic_mapper = rospider_openclaw.semantic_mapper:main',
			'map_trinary = rospider_openclaw.map_trinary:main',
			'console = rospider_openclaw.console:main',
		],
	},
)
