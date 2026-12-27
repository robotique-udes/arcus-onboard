from glob import glob
import os

from setuptools import setup

package_name = 'arcus_onboard_bringup'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Charles McCabe',
    description='Starts the Arcus 3D car',
    license='MIT',
    entry_points={
        'console_scripts': [
            'joint_state_estimator = arcus_onboard_bringup.joint_state_estimator:main',
        ],
    },
)
