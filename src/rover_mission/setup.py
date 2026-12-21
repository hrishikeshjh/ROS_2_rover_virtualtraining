from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'rover_mission'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{package_name}']),
        (f'share/{package_name}', ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools', 'PyYAML'],
    zip_safe=True,
    maintainer='Hrishikesh',
    maintainer_email='hrishikeshjhapersonal@gmail.com',
    description='Autonomous multi-waypoint patrol controller and quantitative metrics logger.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'patrol_waypoints = rover_mission.patrol_waypoints:main',
            'metrics_logger = rover_mission.metrics_logger:main',
        ],
    },
)
