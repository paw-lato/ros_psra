"""Jeden launch dla PC i Jetsona (HIL).

Tryby (`role`):
  all    – PC: symulacja + percepcja + regulator + ewaluacja (domyślny)
  sim    – PC (HIL): tylko symulacja + ewaluacja
  jetson – Jetson (HIL): tylko percepcja + regulator (bez Gazebo/RViz)
"""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
    Shutdown,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


CONTROLLERS = {
    'pid': ('roboracer_pid', 'heading_pid'),
    'stanley': ('control_stanley', 'control_stanley'),
    'pure_pursuit': ('pure_pursuit', 'pure_pursuit'),
}


def _load_profile(pkg_dir: str, name: str) -> tuple[str, str, dict]:
    cfg_path = Path(pkg_dir) / 'config' / 'experiments.yaml'
    cfg = yaml.safe_load(cfg_path.read_text(encoding='utf-8')) or {}
    default_src = str((cfg.get('defaults') or {}).get('path_source', 'camera'))
    for exp in cfg.get('experiments') or []:
        if str(exp.get('name', '')) == name:
            params = {
                str(k): (float(v) if isinstance(v, int) and not isinstance(v, bool) else v)
                for k, v in (exp.get('params') or {}).items()
            }
            return str(exp['controller']), str(exp.get('path_source', default_src)), params
    raise RuntimeError(f'Nie znaleziono profilu "{name}" w {cfg_path}')


def _build_nodes(context):
    pkg_dir = get_package_share_directory('roboracer_sim')
    arg = lambda k: LaunchConfiguration(k).perform(context).strip()

    role = arg('role')
    experiment = arg('experiment')
    controller = arg('controller')
    path_source = arg('path_source')
    use_sim_time = arg('use_sim_time') == 'true'
    params_file = arg('params_file')
    track = 'linefollower_track_easy' if arg('easy') == 'true' else 'linefollower_track'

    exp_params = {}
    if experiment:
        exp_ctrl, exp_src, exp_params = _load_profile(pkg_dir, experiment)
        controller = controller or exp_ctrl
        path_source = path_source or exp_src
    controller = controller or 'pid'
    path_source = path_source or ('camera' if role == 'jetson' else 'gt')
    if controller not in CONTROLLERS:
        raise RuntimeError(f'Nieznany regulator "{controller}" (pid | stanley | pure_pursuit)')
    if path_source not in ('gt', 'camera'):
        raise RuntimeError(f'Nieznane path_source "{path_source}" (gt | camera)')

    actions = [
        LogInfo(msg=f'experiment.launch: role={role}, controller={controller}, path_source={path_source}')
    ]

    # 1. Symulacja (tylko na PC: role = all | sim)
    if role in ('all', 'sim'):
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(pkg_dir, 'launch', 'simulation.launch.py')
                ),
                launch_arguments={
                    'track': track,
                    'rviz': arg('rviz'),
                    'gui': arg('gui'),
                    'body': arg('body'),
                    'model': arg('model'),
                    'rtf': arg('rtf'),
                }.items(),
            )
        )

    # 2. Percepcja + regulator (na PC dla role=all, na Jetsonie dla role=jetson)
    if role in ('all', 'jetson'):
        if path_source == 'camera':
            actions.append(
                Node(
                    package='roboracer_sim',
                    executable='line_perception',
                    name='line_perception',
                    output='screen',
                    parameters=[{'use_sim_time': use_sim_time}],
                )
            )

        executable, node_name = CONTROLLERS[controller]
        base_params = dict(exp_params)
        base_params['use_sim_time'] = use_sim_time
        if controller == 'pid':
            base_params['use_camera'] = path_source == 'camera'
        else:
            base_params['path_source'] = path_source

        ctrl_params = [base_params]
        if params_file:
            ctrl_params.append(params_file)

        actions.append(
            Node(
                package='roboracer_sim',
                executable=executable,
                name=node_name,
                output='screen',
                parameters=ctrl_params,
            )
        )

    # 3. Ewaluacja (tylko na PC: role = all | sim)
    if role in ('all', 'sim'):
        exit_on_finish = arg('exit_on_finish') == 'true'
        evaluate_node = Node(
            package='roboracer_sim',
            executable='evaluate_run',
            name='evaluate_run',
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'controller_name': controller,
                'path_source': path_source,
                'track': track,
                'odom_topic': '/odom_gt',
                'report_period': 10.0,
                'run_name': arg('run_name') or experiment or controller,
                'results_dir': arg('results_dir'),
                'exit_on_finish': exit_on_finish,
                'max_sim_time': float(arg('max_sim_time')),
                'stall_timeout': float(arg('stall_timeout')),
                'start_timeout': float(arg('start_timeout')),
            }],
        )
        actions.append(evaluate_node)
        if exit_on_finish:
            actions.append(
                RegisterEventHandler(
                    OnProcessExit(
                        target_action=evaluate_node,
                        on_exit=[Shutdown(reason='Okrążenie zakończone')],
                    )
                )
            )

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('role', default_value='all', choices=['all', 'sim', 'jetson']),
        DeclareLaunchArgument('controller', default_value=''),
        DeclareLaunchArgument('experiment', default_value=''),
        DeclareLaunchArgument('path_source', default_value=''),
        DeclareLaunchArgument('use_sim_time', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('easy', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('body', default_value='shell', choices=['shell', 'open']),
        DeclareLaunchArgument('model', default_value='gym', choices=['classic', 'gym']),
        DeclareLaunchArgument('rtf', default_value='1.0'),
        DeclareLaunchArgument('params_file', default_value=''),
        DeclareLaunchArgument('run_name', default_value=''),
        DeclareLaunchArgument('results_dir', default_value=''),
        DeclareLaunchArgument('exit_on_finish', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('max_sim_time', default_value='0.0'),
        DeclareLaunchArgument('stall_timeout', default_value='0.0'),
        DeclareLaunchArgument('start_timeout', default_value='0.0'),
        OpaqueFunction(function=_build_nodes),
    ])
