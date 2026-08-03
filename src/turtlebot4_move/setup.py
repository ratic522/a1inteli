from glob import glob

from setuptools import find_packages, setup

package_name = 'turtlebot4_move'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='rokey',
    maintainer_email='youngkim99@kakao.com',
    description='Visual following controller for a TurtleBot 4 and an RC car.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'rc_car_follower = turtlebot4_move.rc_car_follower:main',
            'rc_car_nav_follower = '
            'turtlebot4_move.rc_car_nav_follower:main',
        ],
    },
)
