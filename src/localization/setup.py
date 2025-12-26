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

package_name = 'localization'

setup(
    name=package_name,
    version='0.0.1',
    packages=['localization'],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/localization']),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*.py'))),
        (os.path.join('share', package_name, 'config'), glob(os.path.join('config', '*.yaml'))),
        (os.path.join('share', package_name, 'urdf'), glob(os.path.join('urdf', '*.urdf'))),
    ],
    zip_safe=True,
    maintainer='sds',
    maintainer_email='jinoh2211@gmail.com',
    description='Localization stack (local/global EKF, encoder odom) for ERP-42 with ZED-F9P, VLP-16, ebimu.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            # 각 노드의 main() 진입점 경로
            'encoder_odom_publisher = localization.encoder_odom_publisher:main',
            'encoder_data_extractor = localization.encoder_data_extractor:main',
            'imu_cov_adapter = localization.imu_cov_adapter:main',
            'erp_twist_world = localization.erp_twist_world:main',

        ],
    },
    cmdclass={'develop': DevelopCommand},
)
