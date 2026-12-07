from setuptools import find_packages, setup

package_name = 'safe_rover_alert'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ubuntu',
    maintainer_email='bethe0000@gmail.com',
    description='SAFE ROVER field alarm handling',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'field_alarm = safe_rover_alert.field_alarm:main',
            'buzzer_test = safe_rover_alert.buzzer_test:main',
        ],
    },
)
