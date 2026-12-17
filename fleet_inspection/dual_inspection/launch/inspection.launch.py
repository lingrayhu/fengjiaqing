from pathlib import Path
from tempfile import TemporaryDirectory
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, EmitEvent, ExecuteProcess, GroupAction, IncludeLaunchDescription,
    OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable, TimerAction,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.parameter_descriptions import ParameterValue

from dual_inspection.office import HOMES, ROBOT_COLORS, make_world
from dual_inspection.scenario import make_params, make_robot
from dual_inspection.visualization import make_rviz


def setup(context):
    temporary = TemporaryDirectory(prefix='dual-inspection-')
    directory = Path(temporary.name)
    make_world(directory, LaunchConfiguration('map_repo').perform(context))
    requested_map = LaunchConfiguration('map').perform(context)
    map_file = Path(requested_map).expanduser().resolve() if requested_map else directory / 'lab.yaml'
    if not map_file.is_file():
        raise FileNotFoundError(f'Navigation map not found: {map_file}')
    display_map = '' if requested_map else str(directory / 'lab_display.yaml')
    make_rviz(directory, map_topic='/inspection/display_map' if display_map else '/robot1/map')
    gazebo = Path(get_package_share_directory('gazebo_ros'))
    nav2 = Path(get_package_share_directory('nav2_bringup'))
    model_path = os.pathsep.join(filter(None, (
        str(Path(get_package_share_directory('dual_inspection')) / 'models' / 'gazebo_office'),
        str(Path.home() / '.gazebo' / 'models'),
        os.environ.get('GAZEBO_MODEL_PATH'),
    )))
    world_localization = LaunchConfiguration('localization').perform(context) == 'world'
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
    ]
    for index, (name, pose) in enumerate(HOMES.items()):
        x, y, yaw = pose
        color = ' '.join(str(channel) for channel in (*ROBOT_COLORS[name], 1.0))
        make_robot(directory, name, color)
        params = make_params(directory, nav2 / 'params/nav2_params.yaml', name, pose, world_localization)
        if world_localization:
            actions.append(Node(
                package='tf2_ros', executable='static_transform_publisher',
                namespace=name, name='world_to_odom',
                arguments=['--frame-id', 'map', '--child-frame-id', f'{name}/odom'],
                remappings=[('/tf_static', 'tf_static')],
            ))
        actions.extend([
            Node(package='gazebo_ros', executable='spawn_entity.py',
                 arguments=['-file', str(directory / f'{name}.sdf'), '-entity', name,
                            '-x', str(x), '-y', str(y), '-z', '0.005', '-Y', str(yaw)]),
            Node(package='tf2_ros', executable='static_transform_publisher',
                 namespace=name, name='laser_transform',
                 arguments=['--x', '-0.064', '--z', '0.132', '--frame-id', f'{name}/base_link',
                            '--child-frame-id', f'{name}/laser'],
                 remappings=[('/tf_static', 'tf_static')]),
        ])
        if world_localization:
            # The default uses Gazebo odometry. Activate the map server alone
            # so its lifecycle does not depend on the unused AMCL node.
            actions.append(TimerAction(period=1.0 + index * 1.0, actions=[GroupAction([
                PushRosNamespace(name),
                Node(package='nav2_map_server', executable='map_server', name='map_server',
                     parameters=[{'use_sim_time': True, 'yaml_filename': str(map_file)}]),
                Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                     name='lifecycle_manager_map', parameters=[{
                         'use_sim_time': True, 'autostart': True, 'node_names': ['map_server'],
                     }]),
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(str(nav2 / 'launch/navigation_launch.py')),
                    launch_arguments={
                        'namespace': name, 'use_sim_time': 'true', 'params_file': str(params),
                        'use_composition': 'False', 'log_level': 'warn',
                    }.items(),
                ),
            ])]))
        else:
            actions.append(GroupAction([IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(nav2 / 'launch/bringup_launch.py')),
                launch_arguments={
                    'namespace': name, 'use_namespace': 'true', 'use_sim_time': 'true',
                    'map': str(map_file), 'params_file': str(params),
                    'use_composition': 'False', 'log_level': 'warn',
                }.items(),
            )]))
    dispatcher = Node(
        package='dual_inspection', executable='dispatcher', output='screen',
        parameters=[{
            'use_sim_time': True,
            'world_localization': world_localization,
            'display_map': display_map,
            'policy': LaunchConfiguration('policy'),
            'auto_inject': ParameterValue(LaunchConfiguration('auto_inject'), value_type=bool),
            'output_dir': LaunchConfiguration('output_dir'),
            'assignment_interval': ParameterValue(LaunchConfiguration('assignment_interval'), value_type=float),
            'battery3': ParameterValue(LaunchConfiguration('battery3'), value_type=float),
            'e2_dwell': ParameterValue(LaunchConfiguration('e2_dwell'), value_type=float),
            'start_delay': ParameterValue(LaunchConfiguration('start_delay'), value_type=float),
            'inject_delay': ParameterValue(LaunchConfiguration('inject_delay'), value_type=float),
            'auto_shutdown': ParameterValue(LaunchConfiguration('auto_shutdown'), value_type=bool),
            'formation': ParameterValue(LaunchConfiguration('formation'), value_type=bool),
            'formation_map': str(map_file),
            'shutdown_delay': ParameterValue(LaunchConfiguration('shutdown_delay'), value_type=float),
        }],
    )
    actions.extend([
        RegisterEventHandler(
            OnProcessExit(target_action=dispatcher,
                          on_exit=[EmitEvent(event=Shutdown(reason='Inspection dispatcher exited'))]),
            condition=IfCondition(LaunchConfiguration('auto_shutdown')),
        ),
        dispatcher,
        Node(package='rviz2', executable='rviz2', name='inspection_rviz',
             arguments=['-d', str(directory / 'inspection.rviz')],
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value='', description='Saved Nav2 map YAML in Office coordinates'),
        DeclareLaunchArgument('map_repo', default_value='rmf_demos',
                              description='Legacy argument kept for compatibility; the office world is self-contained'),
        DeclareLaunchArgument('localization', default_value='world', choices=['world', 'amcl'],
                              description='Use Gazebo world odometry or laser AMCL for navigation'),
        DeclareLaunchArgument('auto_shutdown', default_value='false'),
        DeclareLaunchArgument('formation', default_value='false',
                              description='Execute moving formation after inspection and return'),
        DeclareLaunchArgument('shutdown_delay', default_value='5.0'),
        DeclareLaunchArgument('gui', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('auto_inject', default_value='true'),
        DeclareLaunchArgument('assignment_interval', default_value='0.0'),
        DeclareLaunchArgument('battery3', default_value='27.0'),
        DeclareLaunchArgument('e2_dwell', default_value='4.0',
                              description='Inspection dwell time at E2 in simulation seconds'),
        DeclareLaunchArgument('start_delay', default_value='0.0'),
        DeclareLaunchArgument('inject_delay', default_value='0.0'),
        DeclareLaunchArgument('policy', default_value='dynamic', choices=['dynamic', 'time_only']),
        DeclareLaunchArgument('output_dir', default_value='./inspection_runs'),
        OpaqueFunction(function=setup),
    ])
