import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'mgm_waffle'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*launch*')),
        (os.path.join('share', package_name, 'params'), glob('params/*')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*')),
        (os.path.join('share', package_name, 'models'), glob('models/*')),
        (os.path.join('share', package_name, 'world'), glob('world/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Borbiró Dávid',
    maintainer_email='dborbiro@gmail.com',
    description='MGM Waffle robot szimuláció, SLAM, Nav2 és autonóm felderítés csomag',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'pillar_det_node = mgm_waffle.pillar_det_node:main',
            'gate_finder = mgm_waffle.gate_finder:main',
            'Mission_controller = mgm_waffle.Mission_controller:main',
        ],
    },
)
