"""imu_calib (apply_calib 대역) 설치 설정."""
from setuptools import setup

package_name = 'imu_calib'

setup(
	name=package_name,
	version='0.0.1',
	packages=[package_name],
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
	description='apply_calib 대역 (dpkoch/imu_calib 계산)',
	license='BSD-3-Clause',
	entry_points={
		'console_scripts': ['apply_calib = imu_calib.apply_calib:main']
	},
)
