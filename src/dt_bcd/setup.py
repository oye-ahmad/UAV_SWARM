from glob import glob
from setuptools import setup

package_name = 'dt_bcd'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/scripts', glob('scripts/*.sh')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Team Swarm',
    maintainer_email='team@example.com',
    description='Detection-Triggered BCD coverage (side project)',
    license='MIT',
    entry_points={
        'console_scripts': [
            'bcd_planner = dt_bcd.bcd_planner:main',
            'make_map = dt_bcd.make_map:main',
            'executor = dt_bcd.executor:main',
            'target_map = dt_bcd.target_map:main',
            'metrics = dt_bcd.metrics:main',
            'csv_to_mission_params = dt_bcd.csv_to_mission_params:main',
        ],
    },
)
