from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'qr_survivor_search'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='yoyoyoyng',
    maintainer_email='yoyoyoyng@users.noreply.github.com',
    description='ROS 2 QR search robot using a camera, LiDAR, and Nav2.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'qr_search_node = qr_survivor_search.qr_search_node:main',
        ],
    },
)
