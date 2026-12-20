"""Start S4 with either S3 scene, or attach it to an existing simulation."""

from pathlib import Path
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from s4_core.backends import predictor_root


def start(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    mode, scene = arg('mode'), arg('scene')
    actions = []
    if scene != 'existing':
        launch = Path(get_package_share_directory('s3_pedestrian')) / 'launch'
        overlay = Path(get_package_share_directory('s4_prediction')) / 'config/overlays.yaml'
        args = {key: arg(key) for key in ('gui', 'nav2', 'rviz', 'use_sim_time')}
        if scene == 'warehouse':
            args['people'] = arg('people')
        if mode != 'off':
            args['rviz_overlays'] = str(overlay)
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(launch / f'{scene}.launch.py')),
            launch_arguments=args.items()))
    if mode != 'off':
        python = Path(arg('gst_python')).expanduser() if mode == 'gst' else Path(sys.executable)
        if not python.is_file():
            raise FileNotFoundError(f'{python} not found. Set gst_python to gensafe_ros Python.')
        actions.append(Node(
            package='s4_prediction', executable='predict.py', prefix=str(python), output='screen',
            parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time'), 'mode': mode,
                         'predictor_root': arg('predictor_root'), 'alpha': float(arg('alpha')),
                         'show_step': int(arg('show_step'))}],
            additional_env={'MPLBACKEND': 'Agg', 'OPENBLAS_NUM_THREADS': '1',
                            'OMP_NUM_THREADS': '1'}))
    return actions


def generate_launch_description():
    python = Path.home() / 'anaconda3/envs/gensafe_ros/bin/python'
    return LaunchDescription([
        DeclareLaunchArgument('scene', default_value='warehouse',
                              choices=['warehouse', 'crossing', 'existing']),
        DeclareLaunchArgument('mode', default_value='gst', choices=['gst', 'cv', 'off']),
        DeclareLaunchArgument('predictor_root', default_value=predictor_root()),
        DeclareLaunchArgument('gst_python', default_value=str(python)),
        DeclareLaunchArgument('alpha', default_value='0.1'),
        DeclareLaunchArgument('show_step', default_value='0', choices=list('012345')),
        DeclareLaunchArgument('people', default_value='10'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('nav2', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        OpaqueFunction(function=start),
    ])
