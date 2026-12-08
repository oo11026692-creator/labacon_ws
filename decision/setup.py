from glob import glob

from setuptools import find_packages, setup

package_name = 'decision'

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
    description='판단: O 키 입력, 주행/정지 상태 결정',
    license='MIT',
    entry_points={
        'console_scripts': [
            'key_listener = decision.key_listener:main',
            'decision_node = decision.decision_node:main',
        ],
    },
)
