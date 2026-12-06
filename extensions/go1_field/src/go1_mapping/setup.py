from glob import glob
from setuptools import setup
setup(
    name='go1_mapping', version='1.0.0', packages=['go1_mapping'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/go1_mapping']),
        ('share/go1_mapping', ['package.xml', 'LICENSE']),
        ('share/go1_mapping/launch', glob('launch/*.launch.py')),
        ('share/go1_mapping/config', glob('config/*')),
    ],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='Robohack 2', maintainer_email='team@example.invalid',
    description='D500 lidar-only mapping and map export for ROS 2 Humble',
    license='MIT',
    entry_points={'console_scripts': [
        'scan_adapter = go1_mapping.scan_adapter:main',
        'save_map = go1_mapping.save_map:main',
        'synthetic_scan = go1_mapping.synthetic_scan:main',
    ]},
)
