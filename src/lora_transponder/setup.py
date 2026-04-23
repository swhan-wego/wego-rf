from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'lora_transponder'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='SW Han',
    maintainer_email='sw.han@wego-robotics.com',
    description='LoRaWAN transponder bridge between ROS 2 and RAK3172 + ChirpStack.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'bridge_node = lora_transponder.bridge_node:main',
            'receiver_node = lora_transponder.receiver_node:main',
            'downlink_cli = lora_transponder.downlink_cli:main',
        ],
    },
)
