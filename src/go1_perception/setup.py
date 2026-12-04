from glob import glob
from setuptools import find_packages, setup

name = 'go1_perception'
setup(
    name=name, version='0.1.0', packages=find_packages(),
    data_files=[('share/ament_index/resource_index/packages', ['resource/' + name]),
                ('share/' + name, ['package.xml', 'README.md']),
                ('share/' + name + '/launch', glob('launch/*.launch.py')),
                ('share/' + name + '/config', glob('config/*'))],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='Go1 Team', maintainer_email='team@example.invalid',
    description='Go1 onsite team architecture scaffold',
    license='LicenseRef-Pending-Team-Decision',
    entry_points={'console_scripts': ['marker_collector = go1_perception.node:main']},
)
