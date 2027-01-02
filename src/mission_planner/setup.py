from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'mission_planner'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Orhanlogoglu',
    maintainer_email='62307059+Orhanlogoglu@users.noreply.github.com',
    description='Missions (route, patrol, wait, return) in, Nav2 goals out, one at a time',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'mission_planner = mission_planner.planner_node:main',
        ],
    },
)
