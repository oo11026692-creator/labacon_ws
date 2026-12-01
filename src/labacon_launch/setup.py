from setuptools import find_packages, setup
from glob import glob
import os
import subprocess
import sys
from setuptools.command.develop import develop as _develop


class DevelopCommand(_develop):
    user_options = list(_develop.user_options) + [
        ('uninstall', None, 'Remove existing develop installation if present'),
        ('editable', None, 'Ignored compatibility flag for colcon'),
        ('build-directory=', None, 'Build directory placeholder for colcon'),
        ('script-dir=', None, 'Script install directory placeholder for colcon'),
    ]
    boolean_options = list(getattr(_develop, 'boolean_options', [])) + ['uninstall', 'editable']

    def initialize_options(self):
        super().initialize_options()
        self.uninstall = False
        self.editable = False
        self.build_directory = None
        self.script_dir = None

    def run(self):
        if getattr(self, 'uninstall', False):
            egg_link = None
            if getattr(self, 'install_dir', None):
                egg_link = os.path.join(self.install_dir, f"{self.distribution.get_name()}.egg-link")
            if egg_link and os.path.exists(egg_link):
                try:
                    os.remove(egg_link)
                except OSError:
                    pass
            self.uninstall = False
        cmd = [
            sys.executable,
            '-m',
            'pip',
            'install',
            '-e',
            '.',
            '--use-pep517',
            '--no-build-isolation',
            '--disable-pip-version-check',
        ]
        if getattr(self, 'install_dir', None):
            cmd.extend(['--target', self.install_dir])
        if getattr(self, 'no_deps', False):
            cmd.append('--no-deps')
        if getattr(self, 'user', False):
            cmd.append('--user')
        if getattr(self, 'prefix', None):
            cmd.extend(['--prefix', self.prefix])
        if getattr(self, 'index_url', None):
            cmd.extend(['--index-url', self.index_url])
        subprocess.check_call(cmd)

package_name = 'labacon_launch'

urdf_files = glob(os.path.join('urdf', '*.xacro')) + glob(os.path.join('urdf', '*.urdf'))
rviz_files = glob(os.path.join('rviz', '*.rviz'))
world_files = glob(os.path.join('worlds', '*.world'))

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*.py'))),
        (os.path.join('share', package_name, 'urdf'), urdf_files),
        (os.path.join('share', package_name, 'config'), glob(os.path.join('config', '*.yaml')) + glob(os.path.join('config', '*.json'))),
        (os.path.join('share', package_name, 'rviz'), rviz_files),
        (os.path.join('share', package_name, 'worlds'), world_files),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='jio',
    maintainer_email='jinoh2211@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    entry_points={
        'console_scripts': [
            'scan_to_cloud2 = labacon_launch.scan_to_cloud2:main',
            'morai_ego_odom = labacon_launch.morai_bridge:ego_odom_main',
            'morai_cmd_bridge = labacon_launch.morai_bridge:cmd_bridge_main',
            'morai_camera_adapter = labacon_launch.morai_bridge:camera_adapter_main',
            'morai_cloud_to_base = labacon_launch.morai_bridge:cloud_to_base_main',
            'morai_sim_setup = labacon_launch.morai_bridge:sim_setup_main',
            'wall_avoid = labacon_launch.wall_avoid:main',
        ],
    },
    cmdclass={'develop': DevelopCommand},
)
