from glob import glob

from setuptools import find_packages, setup


package_name = 'turtlebot4_nav2_follower'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name],
        ),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='rokey',
    maintainer_email='youngkim99@kakao.com',
    description='Locate and follow an RC car using depth, TF, and Nav2.',
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'rc_car_locator = '
            'turtlebot4_nav2_follower.rc_car_locator:main',
            'nav2_follow_manager = '
            'turtlebot4_nav2_follower.nav2_follow_manager:main',
        ],
    },
)
