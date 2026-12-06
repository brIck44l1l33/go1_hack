from setuptools import setup

name = 'go1_field_mission'
setup(
    name=name, version='0.1.0', packages=[name],
    data_files=[('share/ament_index/resource_index/packages', ['resource/' + name]),
                ('share/' + name, ['package.xml'])],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='Team', maintainer_email='team@example.com',
    description='Task 2 mission runner and waypoint tool', license='GPL-3.0-or-later',
    entry_points={'console_scripts': [
        'mission_runner = go1_field_mission.runner:main',
        'waypoint_tool = go1_field_mission.waypoints:main',
    ]},
)
