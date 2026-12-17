from glob import glob
from setuptools import find_packages, setup

package_name = 'team_04'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*launch.py')),
    ],
    #install_requires=['setuptools'],
    zip_safe=True,
    maintainer='José María López Sánchez',
    maintainer_email='josemarialopezsanchez23@gmail.com',
    description='ROS 2 Python autonomous navigation and multi-robot combat agents (Crono Bot & Bot Royale) for CoppeliaSim',
    license='MIT',
    entry_points={
        'console_scripts': [
            'racer = team_04.racer:main',
            'warrior = team_04.warrior:main',
        ],
    },
)