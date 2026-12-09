"""Jeden launch: symulacja + wybrany regulator + ewaluacja."""

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    Shutdown,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression

from launch_ros.actions import Node


def _build_experiment_nodes(context):
    controller = LaunchConfiguration('controller').perform(context)
    path_source = LaunchConfiguration('path_source').perform(context)
    hil = LaunchConfiguration('hil').perform(context) == 'true'
    easy = LaunchConfiguration('easy').perform(context)
    track = 'linefollower_track_easy' if easy == 'true' else 'linefollower_track'
    params_file = LaunchConfiguration('params_file').perform(context).strip()
    run_name = LaunchConfiguration('run_name').perform(context).strip() or controller
    results_dir = LaunchConfiguration('results_dir').perform(context).strip()
    exit_on_finish = LaunchConfiguration('exit_on_finish').perform(context) == 'true'
    max_sim_time = float(LaunchConfiguration('max_sim_time').perform(context))
    stall_timeout = float(LaunchConfiguration('stall_timeout').perform(context))
    start_timeout = float(LaunchConfiguration('start_timeout').perform(context))

    controller_map = {
        'pid': ('roboracer_pid', 'heading_pid'),
        'stanley': ('control_stanley', 'control_stanley'),
        'pure_pursuit': ('pure_pursuit', 'pure_pursuit'),
    }
    actions = []
    if not hil:
        executable, node_name = controller_map[controller]

        if controller == 'pid':
            ctrl_params = [{
                'use_sim_time': True,
                'use_camera': path_source == 'camera',
            }]
        else:
            ctrl_params = [{
                'use_sim_time': True,
                'path_source': path_source,
            }]
        if params_file:
            ctrl_params.append(params_file)

        controller_node = Node(
            package='roboracer_sim',
            executable=executable,
            name=node_name,
            output='screen',
            parameters=ctrl_params,
        )
        actions.append(controller_node)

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
            'run_name': run_name,
            'results_dir': results_dir,
            'exit_on_finish': exit_on_finish,
            'max_sim_time': max_sim_time,
            'stall_timeout': stall_timeout,
            'start_timeout': start_timeout,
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
    pkg_dir = get_package_share_directory('roboracer_sim')

    controller_arg = DeclareLaunchArgument(
        'controller',
        default_value='pid',
        description='Regulator: pid, stanley albo pure_pursuit',
        choices=['pid', 'stanley', 'pure_pursuit'],
    )
    easy_arg = DeclareLaunchArgument(
        'easy',
        default_value='true',
        description='true = linefollower_track_easy, false = linefollower_track',
    )
    track = PythonExpression([
        "'linefollower_track_easy' if '",
        LaunchConfiguration('easy'),
        "' == 'true' else 'linefollower_track'",
    ])
    rviz_arg = DeclareLaunchArgument(
        'rviz', default_value='true', description='Czy uruchomić RViz',
    )
    gui_arg = DeclareLaunchArgument(
        'gui', default_value='true',
        description='Czy pokazać okno Gazebo (false = headless)',
    )
    body_arg = DeclareLaunchArgument(
        'body', default_value='shell', choices=['shell', 'open'],
        description='Wygląd nadwozia',
    )
    model_arg = DeclareLaunchArgument(
        'model', default_value='gym', choices=['classic', 'gym'],
        description='Wariant modelu: classic (STL) albo gym (GLB)',
    )
    rtf_arg = DeclareLaunchArgument(
        'rtf', default_value='1.0',
        description='Gazebo real_time_factor (1=realtime, >1 szybciej; 0 jest ignorowane)',
    )
    path_source_arg = DeclareLaunchArgument(
        'path_source',
        default_value='gt',
        choices=['gt', 'camera'],
        description='Źródło ścieżki: gt (CSV) albo camera (line_perception)',
    )
    hil_arg = DeclareLaunchArgument(
        'hil',
        default_value='false',
        choices=['true', 'false'],
        description='Tryb HIL: na PC tylko symulacja + ewaluacja, percepcja i regulator na Jetsonie',
    )
    params_file_arg = DeclareLaunchArgument(
        'params_file',
        default_value='',
        description='Opcjonalny plik YAML z parametrami wybranego regulatora',
    )
    run_name_arg = DeclareLaunchArgument(
        'run_name',
        default_value='',
        description='Nazwa przebiegu eksperymentu (używana w results_dir)',
    )
    results_dir_arg = DeclareLaunchArgument(
        'results_dir',
        default_value='',
        description='Katalog zapisu metryk CSV i trajektorii',
    )
    exit_on_finish_arg = DeclareLaunchArgument(
        'exit_on_finish',
        default_value='false',
        description='Zakończ cały launch automatycznie po 1 okrążeniu',
    )
    max_sim_time_arg = DeclareLaunchArgument(
        'max_sim_time',
        default_value='0.0',
        description='Limit czasu symulacji [s] na okrążenie (0 = brak)',
    )
    stall_timeout_arg = DeclareLaunchArgument(
        'stall_timeout',
        default_value='0.0',
        description='Limit czasu symulacji [s] bez postępu na torze (0 = brak)',
    )
    start_timeout_arg = DeclareLaunchArgument(
        'start_timeout',
        default_value='0.0',
        description='Limit czasu symulacji [s] na ruszenie ze startu (0 = brak)',
    )

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_dir, 'launch', 'simulation.launch.py')
        ),
        launch_arguments={
            'track': track,
            'rviz': LaunchConfiguration('rviz'),
            'gui': LaunchConfiguration('gui'),
            'body': LaunchConfiguration('body'),
            'model': LaunchConfiguration('model'),
            'rtf': LaunchConfiguration('rtf'),
        }.items(),
    )

    line_perception_node = Node(
        package='roboracer_sim',
        executable='line_perception',
        name='line_perception',
        output='screen',
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(
            PythonExpression([
                "'", LaunchConfiguration('path_source'), "' == 'camera' and '",
                LaunchConfiguration('hil'), "' != 'true'",
            ])
        ),
    )

    return LaunchDescription([
        controller_arg,
        easy_arg,
        rviz_arg,
        gui_arg,
        body_arg,
        model_arg,
        rtf_arg,
        path_source_arg,
        hil_arg,
        params_file_arg,
        run_name_arg,
        results_dir_arg,
        exit_on_finish_arg,
        max_sim_time_arg,
        stall_timeout_arg,
        start_timeout_arg,
        simulation,
        line_perception_node,
        OpaqueFunction(function=_build_experiment_nodes),
    ])
