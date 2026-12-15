from glob import glob

from setuptools import find_packages, setup

package_name = 'safe_rover_bringup'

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
    maintainer='ubuntu',
    maintainer_email='bethe0000@gmail.com',
    description='SAFE ROVER 전체 실행(demo.launch.py), 가짜 순찰 노드, 관리자 순찰 명령 중계(patrol_cmd)',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'mock_patrol = safe_rover_bringup.mock_patrol:main',
            'patrol_cmd = safe_rover_bringup.patrol_cmd:main',
        ],
    },
)
