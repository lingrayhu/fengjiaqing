"""Explore, validate the observed map, then run the three-robot inspection."""

from datetime import datetime
import json
from pathlib import Path

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, EmitEvent, ExecuteProcess, LogInfo, OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration

from dual_inspection.exploration_report import validate_explored_map


def setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    output = Path(arg('output_dir')).expanduser().resolve() / datetime.now().strftime('course-%Y%m%d-%H%M%S-%f')
    output.mkdir(parents=True, exist_ok=False)
    exploration = output / 'exploration'
    repository = str(Path(arg('map_repo')).expanduser().resolve())
    common = [f'map_repo:={repository}', f'gui:={arg("gui")}', f'rviz:={arg("rviz")}']
    mapping = ExecuteProcess(
        cmd=['ros2', 'launch', 'dual_inspection', 'mapping.launch.py', *common,
             'autonomous:=true', f'exploration_output:={exploration}',
             f'max_exploration_seconds:={arg("max_exploration_seconds")}'],
        name='project02_mapping', output='screen',
    )

    def next_stage(event, state):
        if state.is_shutdown:
            return []
        summary = exploration / 'exploration_summary.json'
        raster = exploration / 'office_explored.yaml'
        if event.returncode or not summary.is_file() or not raster.is_file():
            return stop('自主建图未完成，三车巡检未启动。')
        result = json.loads(summary.read_text())
        if not result['success']:
            return stop('自主探索或返回起点未完成，三车巡检未启动。')
        coverage = validate_explored_map(raster, repository)
        result.update(coverage)
        summary.write_text(json.dumps(result, indent=2))
        if not coverage['inspection_ready']:
            return stop(f'地图覆盖校验未通过：{coverage}')
        demo = ExecuteProcess(
            cmd=['ros2', 'launch', 'dual_inspection', 'demo.launch.py', *common,
                 f'map:={raster}', f'output_dir:={output / "inspection"}', f'formation:={arg("formation")}'],
            name='project10_inspection', output='screen',
        )

        def finished(_, state):
            if state.is_shutdown:
                return []
            reports = list((output / 'inspection').glob('*/summary.json'))
            passed = reports and json.loads(reports[-1].read_text())['success']
            return stop('两阶段演示完成。' if passed else '三车巡检未完成，请检查终端日志。')

        return [LogInfo(msg=f'探索完成并归位，开始三车巡检 | 地图覆盖校验 {coverage}'),
                RegisterEventHandler(OnProcessExit(target_action=demo, on_exit=finished)), demo]

    return [LogInfo(msg=f'运行记录目录 {output}'),
            RegisterEventHandler(OnProcessExit(target_action=mapping, on_exit=next_stage)), mapping]


def stop(message):
    return [LogInfo(msg=message), EmitEvent(event=Shutdown(reason=message))]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map_repo', default_value='rmf_demos'),
        DeclareLaunchArgument('output_dir', default_value='./inspection_runs'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('formation', default_value='true'),
        DeclareLaunchArgument('max_exploration_seconds', default_value='420.0'),
        OpaqueFunction(function=setup),
    ])
