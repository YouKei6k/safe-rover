from glob import glob

from setuptools import find_packages, setup

package_name = 'safe_rover_vision'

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
    description='SAFE ROVER vision: YOLO(ONNX) detection, risk stop',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'detector = safe_rover_vision.detector_node:main',
            'risk_stop = safe_rover_vision.stop_node:main',
            'arm_pose = safe_rover_vision.arm_node:main',
        ],
    },
)
