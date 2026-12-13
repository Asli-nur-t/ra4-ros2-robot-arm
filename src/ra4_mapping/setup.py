import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'ra4_mapping'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*.xacro')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*')),
        (os.path.join('share', package_name, 'maps'), glob('maps/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Aslinur Topcu',
    maintainer_email='aslinur@example.com',
    description='RA4 Rover ile bilinen pozla log-odds doluluk izgarasi haritalama (BLMU7619 final, Soru 2)',
    license='MIT',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'occupancy_mapper = ra4_mapping.occupancy_mapper:main',
            'ground_truth_tf = ra4_mapping.ground_truth_tf:main',
            'save_map = ra4_mapping.map_tools:save_main',
            'map_compare = ra4_mapping.map_tools:compare_main',
            'map_from_bag = ra4_mapping.map_tools:bag_main',
            'make_world = ra4_mapping.world_gen:main',
        ],
    },
)
