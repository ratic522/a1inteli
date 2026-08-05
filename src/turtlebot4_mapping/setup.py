from glob import glob
from os.path import isfile

from setuptools import find_packages, setup

package_name = 'turtlebot4_mapping'
map_files = [path for path in glob('maps/*') if isfile(path)]

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/maps', map_files),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='rokey',
    maintainer_email='youngkim99@kakao.com',
    description='SLAM and map-saving workflow for TurtleBot 4.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'mapping_initializer = '
            'turtlebot4_mapping.mapping_initializer:main',
            'map_pose_saver = turtlebot4_mapping.map_pose_saver:main',
        ],
    },
)
