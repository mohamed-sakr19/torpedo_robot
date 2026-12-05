import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'torpedo_robot'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='mohamedsakr',
    maintainer_email='mohamedsakr@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
        entry_points={
        'console_scripts': [
            'esp_bridge_node = torpedo_robot.esp_bridge_node:main',
            'teleop_node = torpedo_robot.teleop_node:main',
            'camera_node = torpedo_robot.camera_node:main',
            'gui_node = torpedo_robot.gui_node:main',
            'cube_detector_node = torpedo_robot.cube_detector_node:main',
            'fake_esp32 = torpedo_robot.fake_esp32:main',
        ],
    },
)
