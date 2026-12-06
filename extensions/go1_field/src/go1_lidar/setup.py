from setuptools import setup

setup(
    name='go1_lidar',
    version='1.0.0',
    packages=['go1_lidar'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/go1_lidar']),
        ('share/go1_lidar', ['package.xml', 'LICENSE']),
        ('share/go1_lidar/launch', ['launch/lidar.launch.py']),
    ],
    install_requires=['setuptools'],
    maintainer='Robohack 2',
    maintainer_email='team@example.invalid',
    description='Hotplug LDROBOT D500 LaserScan publisher',
    license='MIT',
    entry_points={'console_scripts': ['lidar = go1_lidar.node:main']},
)
