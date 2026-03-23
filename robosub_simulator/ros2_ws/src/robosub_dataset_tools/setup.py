from setuptools import setup
import os
from glob import glob

package_name = 'robosub_dataset_tools'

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
    description='Dataset recording and domain randomization for RoboSub',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'dataset_recorder  = robosub_dataset_tools.dataset_recorder:main',
            'domain_randomizer = robosub_dataset_tools.domain_randomizer:main',
        ],
    },
)
