from glob import glob

from setuptools import find_packages, setup

package_name = 'perception'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='sds',
    maintainer_email='sds@example.com',
    description='인지: 카메라 차선 검출, 라이다 전방 거리',
    license='MIT',
    entry_points={
        'console_scripts': [
            'camera_node = perception.camera_node:main',
            'lidar_node = perception.wall_detector:main',
        ],
    },
)
