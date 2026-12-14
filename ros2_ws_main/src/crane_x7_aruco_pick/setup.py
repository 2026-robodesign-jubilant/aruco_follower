from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'crane_x7_aruco_pick'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
            glob(os.path.join('launch', '*launch.[pxy][yma]*'))),
        (os.path.join('share', package_name, 'config'),
            glob(os.path.join('config', '*'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='YamamotoSoya',
    maintainer_email='arukahole137@gmail.com',
    description='ArUco marker based pick and place for CRANE-X7',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'marker_tf = crane_x7_aruco_pick.marker_tf:main',
            'follow_marker = crane_x7_aruco_pick.follow_marker:main',
            'marker_corners = crane_x7_aruco_pick.marker_corners:main',
            'arm_skill_server = crane_x7_aruco_pick.arm_skill_server:main',
            'card_tf = crane_x7_aruco_pick.card_tf:main',
        ],
    },
)
