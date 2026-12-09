from setuptools import find_packages, setup

package_name = 'petoi_bridge'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='felix',
    description='ROS 2 Twist -> Petoi OpenCat ESP32 WebSocket bridge',
    license='MIT',
    entry_points={
        'console_scripts': [
            'petoi_subscriber = petoi_bridge.petoi_subscriber:main',
            'petoi_camera = petoi_bridge.petoi_camera:main',
        ],
    },
)
