import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'ra4_thermal'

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
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Aslinur Topcu',
    maintainer_email='aslinur@example.com',
    description='RA4 tutucu kol icin sanal sicaklik sensoru, sicaklik refleksi, nesne tasima, panel ve degerlendirme',
    license='MIT',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'virtual_thermo_sensor = ra4_thermal.virtual_thermo_sensor:main',
            'thermal_reflex = ra4_thermal.thermal_reflex:main',
            'thermal_eval = ra4_thermal.thermal_eval:main',
            'object_carrier = ra4_thermal.object_carrier:main',
            'thermal_visualizer = ra4_thermal.thermal_visualizer:main',
            'thermal_summary = ra4_thermal.thermal_eval:summarize',
            'make_scene = ra4_thermal.thermal_eval:make_scene',
            'thermal_experiments = ra4_thermal.experiments:main',
            'thermal_noise_study = ra4_thermal.noise_study:main',
        ],
    },
)
