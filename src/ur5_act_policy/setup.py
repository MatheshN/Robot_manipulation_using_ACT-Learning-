import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'ur5_act_policy'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.sdf')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='mathesh',
    maintainer_email='matheshmsd21@gmail.com',
    description='From-scratch ACT pipeline for UR5 in Gazebo Harmonic',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'teleop_and_record = ur5_act_policy.teleop_and_record:main',
        ],
    },
)
