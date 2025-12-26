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

package_name = 'cone_perception'

# Function to recursively get files for data_files
def get_data_files(data_dir):
    data_files = []
    for (dirpath, dirnames, filenames) in os.walk(data_dir):
        install_dir = os.path.join('share', package_name, dirpath)
        data_files.append((install_dir, [os.path.join(dirpath, f) for f in filenames]))
    return data_files

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'data'), glob(os.path.join('data', '*'))),
    ] + get_data_files('yolov5'),
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='sds',
    maintainer_email='kimsoo04172@gmail.com',
    description='Perception nodes for cones: LiDAR, YOLOv5, fusion, projector.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'static_camera_info_pub = cone_perception.static_camera_info_pub:main',
            'lidar_sensor_node = cone_perception.lidar_sensor_node:main',
            'lidar_cone_cluster_node = cone_perception.lidar_cone_cluster_node:main',
            'yolov5_cone_detector = cone_perception.yolov5_cone_detector:main',
            'cone_fusion_node_left = cone_perception.cone_fusion_node_left:main',
            'cone_fusion_node_right = cone_perception.cone_fusion_node_right:main',
            'cone_fusion_node_center = cone_perception.cone_fusion_node_center:main',
            'cone_projector_node = cone_perception.cone_projector_node:main',
            'cone_odom_transform_node = cone_perception.cone_odom_transform_node:main',
            'path_planner_node = cone_perception.path_planner_node:main',
        ],
    },
    cmdclass={'develop': DevelopCommand},
)
