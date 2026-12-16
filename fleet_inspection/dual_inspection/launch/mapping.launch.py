"""Drive one simulated robot by keyboard while SLAM Toolbox builds the Office map."""

from pathlib import Path
from tempfile import TemporaryDirectory
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction,
    RegisterEventHandler, SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from dual_inspection.office import HOMES, make_world
from dual_inspection.scenario import make_robot
from dual_inspection.visualization import make_rviz


def setup(context):
    temporary = TemporaryDirectory(prefix='office-mapping-')
    directory = Path(temporary.name)
    make_world(directory, LaunchConfiguration('map_repo').perform(context))
    make_robot(directory, 'robot1', '0.13 0.63 0.97 1', namespaced_tf=False)
    make_rviz(directory, mapping=True)
    gazebo = Path(get_package_share_directory('gazebo_ros'))
    x, y, yaw = HOMES['robot1']
    model_path = os.pathsep.join(filter(None, (
        str(Path(get_package_share_directory('dual_inspection')) / 'models' / 'gazebo_office'),
        str(Path.home() / '.gazebo' / 'models'),
        os.environ.get('GAZEBO_MODEL_PATH'),
    )))
    return [
        RegisterEventHandler(OnShutdown(on_shutdown=[
            OpaqueFunction(function=lambda _: temporary.cleanup() or [])
        ])),
        SetEnvironmentVariable('GAZEBO_MODEL_PATH', model_path),
        SetEnvironmentVariable('GAZEBO_MODEL_DATABASE_URI', ''),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gazebo / 'launch/gzserver.launch.py')),
            launch_arguments={'world': str(directory / 'lab.world'), 'server_required': 'true'}.items(),
        ),
        ExecuteProcess(cmd=['gzclient'], condition=IfCondition(LaunchConfiguration('gui'))),
        Node(package='gazebo_ros', executable='spawn_entity.py',
             arguments=['-file', str(directory / 'robot1.sdf'), '-entity', 'robot1',
                        '-x', str(x), '-y', str(y), '-z', '0.005', '-Y', str(yaw)]),
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--x', '-0.064', '--z', '0.132', '--frame-id', 'robot1/base_link', '--child-frame-id', 'robot1/laser']),
        Node(package='slam_toolbox', executable='async_slam_toolbox_node', output='screen',
             parameters=[{
                 'use_sim_time': True, 'mode': 'mapping', 'map_frame': 'map',
                 'odom_frame': 'robot1/odom', 'base_frame': 'robot1/base_link', 'scan_topic': '/robot1/scan',
                 'resolution': 0.04, 'min_laser_range': 0.08, 'max_laser_range': 9.95,
                 'map_update_interval': 1.0, 'minimum_travel_distance': 0.12,
                 'minimum_travel_heading': 0.12, 'minimum_time_interval': 0.2,
                 'transform_publish_period': 0.05, 'do_loop_closing': True,
             }]),
        Node(package='rviz2', executable='rviz2', name='mapping_rviz',
             arguments=['-d', str(directory / 'inspection.rviz')], parameters=[{'use_sim_time': True}],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map_repo', default_value='rmf_demos',
                              description='Legacy argument kept for compatibility; the office world is self-contained'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        OpaqueFunction(function=setup),
    ])
