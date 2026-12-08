from glob import glob

from setuptools import find_packages, setup

package_name = 'control'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*.json')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='sds',
    maintainer_email='sds@example.com',
    description='제어: MORAI 명령 변환, MORAI ROS2 토픽 설정',
    license='MIT',
    entry_points={
        'console_scripts': [
            'control_node = control.control_node:main',
            'sim_gateway = control.sim_gateway:main',
            'morai_setup = control.morai_setup:main',
        ],
    },
)
