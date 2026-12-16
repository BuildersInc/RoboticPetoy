from glob import glob

from setuptools import find_packages, setup

package_name = 'petoi_nav'
nodes = ['camera', 'calibration', 'localization', 'grid_manager', 'planner', 'motion_controller',
         'navigator', 'visualization', 'auto', 'gripper']

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml') + glob('config/*.xml')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='felix',
    description='Camera based localization and grid navigation for a Petoi robot',
    license='MIT',
    entry_points={
        'console_scripts': [f'{name}_node = petoi_nav.{name}_node:main' for name in nodes],
    },
)
