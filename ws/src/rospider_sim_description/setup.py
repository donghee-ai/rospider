"""rospider_sim_description 패키지 설치 설정."""
import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'rospider_sim_description'


def share(folder: str) -> str:
	"""install 공간의 share/rospider_sim_description/<folder> 경로."""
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
		(share('urdf'), glob('urdf/*.xacro')),
		# 공식 URDF 사본 (end_RM 원점만 고침, urdf/official_fixed/README.md)
		(share('urdf/official_fixed'), glob('urdf/official_fixed/*.xacro')),
		(share('config'), glob('config/*.yaml')),
	],
	install_requires=['setuptools'],
	zip_safe=True,
	maintainer='RobosEasy',
	maintainer_email='danny20049090@gmail.com',
	description=(
		'ROSpider 시뮬용 로봇 모델: 공식 URDF 래퍼 xacro, 시뮬 URDF 생성(충돌 메시·질량·서보 '
		'한계), ros2_control 설정 (백엔드 공통)'
	),
	license='Proprietary',
	entry_points={
		'console_scripts':
			[
				# {실행이름} = {모듈경로}:{함수명}
				'make_sim_urdf = rospider_sim_description.make_sim_urdf:main',
				'hardware = rospider_sim_description.hardware:main',
				'finger_boxes = rospider_sim_description.finger_boxes:main',
				'gripper_geometry ='
				' rospider_sim_description.gripper_geometry:main',
				'servo_locate = rospider_sim_description.servo_locate:main',
			],
	},
)
