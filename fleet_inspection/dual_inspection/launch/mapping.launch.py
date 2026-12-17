"""Run SLAM Toolbox with either keyboard control or autonomous exploration."""

import os
from pathlib import Path
from tempfile import TemporaryDirectory

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, EmitEvent, ExecuteProcess, GroupAction, IncludeLaunchDescription,
    OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.parameter_descriptions import ParameterValue
import yaml

from dual_inspection.office import HOMES, make_world
from dual_inspection.scenario import LASER_HEIGHT, LASER_MIN_RANGE, make_params, make_robot
from dual_inspection.visualization import make_rviz


def setup(context):
    temporary = TemporaryDirectory(prefix='office-mapping-')
    directory = Path(temporary.name)
    make_world(directory, LaunchConfiguration('map_repo').perform(context))
    autonomous = LaunchConfiguration('autonomous').perform(context).lower() == 'true'
    tf = [('/tf', '/robot1/tf'), ('/tf_static', '/robot1/tf_static')] if autonomous else []
    make_robot(directory, 'robot1', '0.13 0.63 0.97 1', namespaced_tf=autonomous)
    make_rviz(directory, mapping=True, exploring=autonomous)
    gazebo = Path(get_package_share_directory('gazebo_ros'))
    model_path = os.pathsep.join(filter(None, (
        str(Path(get_package_share_directory('dual_inspection')) / 'models' / 'gazebo_office'),
        str(Path.home() / '.gazebo' / 'models'),
        os.environ.get('GAZEBO_MODEL_PATH'),
    )))
    x, y, yaw = HOMES['robot1']
    actions = [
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
             arguments=['--x', '-0.064', '--z', str(LASER_HEIGHT), '--frame-id', 'robot1/base_link', '--child-frame-id', 'robot1/laser'],
             parameters=[{'use_sim_time': True}], remappings=tf),
        Node(package='slam_toolbox', executable='async_slam_toolbox_node', output='screen',
             parameters=[{
                 'use_sim_time': True, 'mode': 'mapping', 'map_frame': 'map',
                 'odom_frame': 'robot1/odom', 'base_frame': 'robot1/base_link', 'scan_topic': '/robot1/scan',
                 'resolution': 0.04, 'min_laser_range': LASER_MIN_RANGE, 'max_laser_range': 9.95,
                 'map_update_interval': 1.0, 'minimum_travel_distance': 0.12,
                 'minimum_travel_heading': 0.12, 'minimum_time_interval': 0.2,
                 'transform_publish_period': 0.05, 'do_loop_closing': True,
                 # The simulated odometry already reports world poses. Use it
                 # for autonomous mapping so late scan matches cannot shift
                 # the grid relative to the fixed inspection waypoints.
                 **({'use_scan_matching': False, 'do_loop_closing': False} if autonomous else {}),
             }], remappings=tf),
        Node(package='rviz2', executable='rviz2', name='mapping_rviz',
             arguments=['-d', str(directory / 'inspection.rviz')], parameters=[{'use_sim_time': True}],
             condition=IfCondition(LaunchConfiguration('rviz')), remappings=tf),
    ]
    if autonomous:
        nav2 = Path(get_package_share_directory('nav2_bringup'))
        params_file = make_params(directory, nav2 / 'params/nav2_params.yaml', 'robot1', HOMES['robot1'])
        params = yaml.safe_load(params_file.read_text())
        global_costmap = params['global_costmap']['global_costmap']['ros__parameters']
        global_costmap['static_layer']['map_topic'] = '/map'
        params['planner_server']['ros__parameters']['GridBased']['allow_unknown'] = False
        params_file.write_text(yaml.safe_dump(params, sort_keys=False))
        explorer = Node(package='dual_inspection', executable='explore', output='screen',
                        remappings=tf, parameters=[{
                            'use_sim_time': True, 'output_dir': LaunchConfiguration('exploration_output'),
                            'max_exploration_seconds': ParameterValue(
                                LaunchConfiguration('max_exploration_seconds'), value_type=float),
                        }])
        actions.extend([
            GroupAction([
                PushRosNamespace('robot1'),
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(str(nav2 / 'launch/navigation_launch.py')),
                    launch_arguments={'namespace': 'robot1', 'use_sim_time': 'true',
                                      'params_file': str(params_file), 'log_level': 'warn'}.items(),
                ),
            ]),
            RegisterEventHandler(OnProcessExit(target_action=explorer, on_exit=[
                EmitEvent(event=Shutdown(reason='Autonomous mapping finished')),
            ])),
            explorer,
        ])
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map_repo', default_value='rmf_demos'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('autonomous', default_value='false'),
        DeclareLaunchArgument('exploration_output', default_value='./exploration'),
        DeclareLaunchArgument('max_exploration_seconds', default_value='420.0'),
        OpaqueFunction(function=setup),
    ])
