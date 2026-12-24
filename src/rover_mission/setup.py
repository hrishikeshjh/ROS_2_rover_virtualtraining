from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'rover_mission'

setup(
    name=package_name,
    version='0.2.0',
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
    description='Autonomous multi-waypoint patrol, frontier exploration, battery docking, and RGB-D person safety.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'patrol_waypoints = rover_mission.patrol_waypoints:main',
            'metrics_logger = rover_mission.metrics_logger:main',
            'frontier_explorer = rover_mission.frontier_explorer:main',
            'battery_dock_manager = rover_mission.battery_dock_manager:main',
            'person_detector = rover_mission.person_detector:main',
            'pointcloud_downsample = rover_mission.pointcloud_downsample:main',
            'amcl_recovery = rover_mission.amcl_recovery:main',
            'apriltag_docking = rover_mission.apriltag_docking:main',
            'mission_executive = rover_mission.mission_executive:main',
            'semantic_map_server = rover_mission.semantic_map_server:main',
            'ate_rpe_benchmark = rover_mission.ate_rpe_benchmark:main',
            'web_dashboard = rover_mission.web_dashboard:main',
            'fleet_dispatcher = rover_mission.fleet_dispatcher:main',
        ],
    },
)
