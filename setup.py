from setuptools import find_packages, setup
import os
from glob import glob
package_name = 'crazyflie_test'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'),
            glob('config/*.yaml') + glob('config/*.txt') + glob('config/*.rviz')),
        (os.path.join('share', package_name, 'data'), glob('data/*.csv')),
        (os.path.join('share', package_name, 'maps'), glob('maps/*.xml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='shoham_and_elad',
    maintainer_email='shoham_and_elad@todo.todo',
    description='TODO: Package description',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'hello_world = crazyflie_test.hello_world:main',
            'figure8 = crazyflie_test.figure8:main',
            'fly = crazyflie_test.fly:main',
        ],
    },
)