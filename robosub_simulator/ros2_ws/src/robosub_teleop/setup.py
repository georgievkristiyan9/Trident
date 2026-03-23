from setuptools import setup
import os
from glob import glob

package_name = 'robosub_teleop'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'),
            glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='RoboSub Simulator Team',
    maintainer_email='robosub_sim@example.com',
    description='Teleoperation for RoboSub simulator',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'keyboard_teleop  = robosub_teleop.keyboard_teleop:main',
            'joystick_teleop  = robosub_teleop.joystick_teleop:main',
        ],
    },
)
