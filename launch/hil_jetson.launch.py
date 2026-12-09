"""Launch na Jetsonie (HIL albo prawdziwe auto): percepcja + wybrany regulator.

Przykłady:
  ros2 launch roboracer_sim hil_jetson.launch.py controller:=stanley path_source:=camera
  ros2 launch roboracer_sim hil_jetson.launch.py experiment:=stanley_cam_smooth
  ros2 launch roboracer_sim hil_jetson.launch.py controller:=pid path_source:=camera params_file:=/tmp/params.yaml
"""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


CONTROLLER_MAP = {
    'pid': ('roboracer_pid', 'heading_pid'),
    'stanley': ('control_stanley', 'control_stanley'),
    'pure_pursuit': ('pure_pursuit', 'pure_pursuit'),
}


def _normalize_params(raw_params: dict) -> dict:
    """Konwertuje int -> float (bez bool), bo parametry regulatorów są typu DOUBLE."""
    out = {}
    for key, val in (raw_params or {}).items():
        if isinstance(val, int) and not isinstance(val, bool):
            out[str(key)] = float(val)
        else:
            out[str(key)] = val
    return out


def _load_experiment_profile(config_file: str, experiment_name: str) -> tuple[str, dict]:
    cfg_path = Path(config_file)
    if not cfg_path.is_file():
        raise RuntimeError(f'Nie znaleziono pliku konfiguracji eksperymentów: {cfg_path}')

    cfg = yaml.safe_load(cfg_path.read_text(encoding='utf-8')) or {}
    experiments = cfg.get('experiments') or []
    available = []
    for exp in experiments:
        name = str(exp.get('name', ''))
        available.append(name)
        if name == experiment_name:
            ctrl = str(exp.get('controller', '')).strip()
            params = _normalize_params(exp.get('params') or {})
            return ctrl, params

    raise RuntimeError(
        f'Nie znaleziono profilu "{experiment_name}" w {cfg_path}. '
        f'Dostępne: {", ".join(available)}'
    )


def _build_jetson_nodes(context):
    controller = LaunchConfiguration('controller').perform(context).strip()
    experiment = LaunchConfiguration('experiment').perform(context).strip()
    config_file = LaunchConfiguration('config_file').perform(context).strip()
    path_source = LaunchConfiguration('path_source').perform(context).strip().lower()
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).strip().lower() == 'true'
    params_file = LaunchConfiguration('params_file').perform(context).strip()
    camera_topic = LaunchConfiguration('camera_topic').perform(context).strip()
    odom_topic = LaunchConfiguration('odom_topic').perform(context).strip()

    exp_params = {}
    if experiment:
        exp_ctrl, exp_params = _load_experiment_profile(config_file, experiment)
        if not controller:
            controller = exp_ctrl

    if not controller:
        controller = 'stanley'

    if controller not in CONTROLLER_MAP:
        raise RuntimeError(
            f'Nieznany regulator "{controller}". Dozwolone: {", ".join(CONTROLLER_MAP)}'
        )

    executable, node_name = CONTROLLER_MAP[controller]

    base_params = dict(exp_params)
    base_params['use_sim_time'] = use_sim_time
    if controller == 'pid':
        base_params['use_camera'] = path_source == 'camera'
    else:
        base_params['path_source'] = path_source
    if controller == 'stanley' and odom_topic:
        base_params['odom_topic'] = odom_topic

    ctrl_params = [base_params]
    if params_file:
        if not os.path.isfile(params_file):
            raise RuntimeError(f'Nie znaleziono pliku params_file: {params_file}')
        ctrl_params.append(params_file)

    actions = [
        LogInfo(
            msg=(
                f'HIL Jetson start: controller={controller}, path_source={path_source}, '
                f'use_sim_time={use_sim_time}, experiment={experiment or "-"}, '
                f'params_file={params_file or "-"}'
            )
        )
    ]

    if path_source == 'camera':
        cam_remappings = []
        if camera_topic and camera_topic != '/camera/color/image_raw':
            cam_remappings.append(('/camera/color/image_raw', camera_topic))
        actions.append(
            Node(
                package='roboracer_sim',
                executable='line_perception',
                name='line_perception',
                output='screen',
                parameters=[{'use_sim_time': use_sim_time}],
                remappings=cam_remappings,
            )
        )

    ctrl_remappings = []
    if controller != 'stanley' and odom_topic and odom_topic != '/odom_gt':
        ctrl_remappings.append(('/odom_gt', odom_topic))

    actions.append(
        Node(
            package='roboracer_sim',
            executable=executable,
            name=node_name,
            output='screen',
            parameters=ctrl_params,
            remappings=ctrl_remappings,
        )
    )

    return actions


def generate_launch_description():
    pkg_dir = get_package_share_directory('roboracer_sim')
    default_cfg = os.path.join(pkg_dir, 'config', 'experiments.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'controller',
            default_value='',
            description='Regulator: pid, stanley albo pure_pursuit (puste = z experiment lub stanley)',
        ),
        DeclareLaunchArgument(
            'experiment',
            default_value='',
            description='Opcjonalna nazwa profilu z config/experiments.yaml (np. stanley_cam_smooth)',
        ),
        DeclareLaunchArgument(
            'config_file',
            default_value=default_cfg,
            description='Plik YAML z definicjami eksperymentów dla argumentu experiment',
        ),
        DeclareLaunchArgument(
            'path_source',
            default_value='camera',
            choices=['camera', 'gt'],
            description='Źródło ścieżki: camera (line_perception) albo gt (/track/get_path)',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            choices=['true', 'false'],
            description='true dla HIL z Gazebo na PC, false dla prawdziwego auta',
        ),
        DeclareLaunchArgument(
            'params_file',
            default_value='',
            description='Opcjonalny plik ROS YAML z parametrami regulatora (nadpisuje experiment)',
        ),
        DeclareLaunchArgument(
            'camera_topic',
            default_value='/camera/color/image_raw',
            description='Temat obrazu dla line_perception',
        ),
        DeclareLaunchArgument(
            'odom_topic',
            default_value='/odom_gt',
            description='Temat odometrii dla regulatora',
        ),
        OpaqueFunction(function=_build_jetson_nodes),
    ])
