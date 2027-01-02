from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'stereo_depth'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'),
            glob('config/*.json')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Alper Kucukkomurler',
    maintainer_email='kucukkomurler.alper@gmail.com',
    description='Simulated ZED depth (ground truth + error model, or SGBM) '
                'and per-range-bin depth evaluation',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'stereo_depth = stereo_depth.stereo_depth_node:main',
            'depth_evaluation = stereo_depth.depth_evaluation_node:main',
        ],
    },
)
