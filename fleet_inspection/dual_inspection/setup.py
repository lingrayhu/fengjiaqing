from glob import glob
from setuptools import setup

setup(
    name='dual_inspection',
    version='0.1.0',
    packages=['dual_inspection'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/dual_inspection']),
        ('share/dual_inspection', ['package.xml']),
        ('share/dual_inspection/launch', [
            'launch/inspection.launch.py',
            'launch/demo.launch.py',
            'launch/mapping.launch.py',
        ]),
        ('share/dual_inspection/models/turtlebot3_waffle_pi',
         glob('models/turtlebot3_waffle_pi/*')),
        ('share/dual_inspection/models/gazebo_office/bookshelf',
         glob('models/gazebo_office/bookshelf/*')),
        ('share/dual_inspection/models/gazebo_office/cabinet',
         glob('models/gazebo_office/cabinet/*')),
        ('share/dual_inspection/models/gazebo_office/cafe_table',
         glob('models/gazebo_office/cafe_table/*.*')),
        ('share/dual_inspection/models/gazebo_office/cafe_table/meshes',
         glob('models/gazebo_office/cafe_table/meshes/*')),
        ('share/dual_inspection/models/gazebo_office/cafe_table/materials/textures',
         glob('models/gazebo_office/cafe_table/materials/textures/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Course project team',
    maintainer_email='maintainer@example.com',
    description='Three-robot inspection and corridor scheduling with ROS 2 and Nav2',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'dispatcher = dual_inspection.dispatcher:main',
        ],
    },
)
