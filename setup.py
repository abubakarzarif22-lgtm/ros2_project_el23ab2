import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'ros2_project_el23ab2'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*.[pxy][yma]*'))),
        (os.path.join('share', package_name, 'maps'), glob(os.path.join('map', '*'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='el23ab2',
    maintainer_email='el23ab2@leeds.ac.uk',
    description='ROS2 Project',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'project = ros2_project_el23ab2.project:main',
        ],
    },
)