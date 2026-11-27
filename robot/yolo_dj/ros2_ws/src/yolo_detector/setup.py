import os
from glob import glob

from setuptools import setup

package_name = 'yolo_detector'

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
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ai-worker-yolo',
    maintainer_email='hayoung0730@gmail.com',
    description='YOLO person detection and head-yaw person scanner for AI Worker.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'yolo_node = yolo_detector.yolo_node:main',
            'person_scanner = yolo_detector.person_scanner:main',
            'base_scanner = yolo_detector.base_scanner:main',
            'fake_camera = yolo_detector.fake_camera:main',
        ],
    },
)
