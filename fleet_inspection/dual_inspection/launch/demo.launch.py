"""Launch the complete three-robot course demonstration."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    inspection = Path(__file__).with_name('inspection.launch.py')
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value='', description='Saved Nav2 map YAML in Office coordinates'),
        DeclareLaunchArgument('map_repo', default_value='rmf_demos',
                              description='Path to the Open-RMF rmf_demos checkout'),
        DeclareLaunchArgument('output_dir', default_value='./inspection_runs'),
        DeclareLaunchArgument('auto_inject', default_value='true',
                              description='Automatically submit the E3 inspection'),
        DeclareLaunchArgument('battery3', default_value='27.0'),
        DeclareLaunchArgument('policy', default_value='dynamic', choices=['dynamic', 'time_only']),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('auto_shutdown', default_value='true'),
        DeclareLaunchArgument('formation', default_value='true'),
        DeclareLaunchArgument('start_delay', default_value='3.0'),
        DeclareLaunchArgument('assignment_interval', default_value='1.5'),
        DeclareLaunchArgument('e2_dwell', default_value='17.0'),
        DeclareLaunchArgument('shutdown_delay', default_value='12.0'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(inspection))),
    ])
