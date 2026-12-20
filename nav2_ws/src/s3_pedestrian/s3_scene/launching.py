from pathlib import Path
from xml.etree import ElementTree

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.logging import launch_config
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
import yaml

from . import JACKETS
from .vehicle import dress_robot
from .warehouse import Warehouse
from .workers import ROUTES


def baseline(filename, **kwargs):
    source = PathJoinSubstitution([FindPackageShare('nav2_foxy'), 'launch', filename])
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(source), **kwargs)


def spawn_robot(context, warehouse):
    share = Path(FindPackageShare('nav2_foxy').perform(context))
    robot = ElementTree.parse(share / 'gazebo/models/rect_omni/model.sdf')
    # Denser beams cover cells skipped by raytracing a 360-sample scan on the 5 cm grid.
    robot.find(".//sensor[@name='laser']/ray/scan/horizontal/samples").text = '1080'
    model = Path(launch_config.log_dir) / 's3_rect_omni.sdf'
    if warehouse:
        dress_robot(robot, model.parent)
    robot.write(model)
    return [baseline('spawn_robot.launch.py', launch_arguments={
        'robot_model': str(model),
    }.items())]


def start_nav2(context, warehouse, count):
    # Keep the original static baseline intact and record the S3 settings per launch.
    share = Path(FindPackageShare('nav2_foxy').perform(context))
    log = Path(launch_config.log_dir)
    params = yaml.safe_load((share / 'config/nav2/nav2_params.yaml').read_text())
    for layer in ('local_costmap', 'global_costmap'):
        scan = params[layer][layer]['ros__parameters']['obstacle_layer']['scan']
        # Gazebo reports +Inf for rays with no obstacle in the 10 m range.
        scan['inf_is_valid'] = True
        if 'obstacle_max_range' in scan:
            scan['obstacle_range'] = scan.pop('obstacle_max_range')  # Foxy parameter name
    params_file = log / 's3_nav2.yaml'
    params_file.write_text(yaml.safe_dump(params, sort_keys=False))

    rviz = yaml.safe_load((share / 'rviz/nav2.rviz').read_text())
    for index in range(1, count + 1):
        color = '255; 125; 20'
        if warehouse:
            color = '; '.join(str(round(255 * float(c))) for c in JACKETS[index-1].split())
        rviz['Visualization Manager']['Displays'].append({
            'Class': 'rviz_default_plugins/Path', 'Name': f'Pedestrian {index} history',
            'Enabled': True, 'Value': True, 'Buffer Length': 1,
            'Topic': {'Value': f'/s3/history/id_{index}', 'Depth': 1},
            'Color': color, 'Line Style': 'Billboards', 'Line Width': 0.045,
        })
    if warehouse:
        rviz['Visualization Manager']['Displays'].append({
            'Class': 'rviz_default_plugins/MarkerArray', 'Name': 'Warehouse traffic',
            'Enabled': True, 'Value': True, 'Topic': {'Value': '/s3/markers', 'Depth': 1},
        })
    overlays = LaunchConfiguration('rviz_overlays').perform(context)
    if overlays:
        rviz['Visualization Manager']['Displays'].extend(yaml.safe_load(Path(overlays).read_text()))
    rviz_file = log / 's3.rviz'
    rviz_file.write_text(yaml.safe_dump(rviz, sort_keys=False))
    args = {'params_file': str(params_file), 'rviz_config': str(rviz_file)}
    if warehouse:
        args['map'] = str(log / 'warehouse.yaml')
    return [baseline('nav2.launch.py', launch_arguments=args.items())]


def start_scene(context, warehouse):
    folder = Path(launch_config.log_dir)
    count = 1
    if warehouse:
        count = int(LaunchConfiguration('people').perform(context))
        if not 1 <= count <= len(ROUTES):
            raise ValueError(f'people must be between 1 and {len(ROUTES)}')
        Warehouse().write(folder, count)
        scene = [baseline('gazebo.launch.py', launch_arguments={
            'world': str(folder / 'warehouse.world'),
        }.items())]
    else:
        pedestrian = PathJoinSubstitution([
            FindPackageShare('s3_pedestrian'), 'models', 'pedestrian.sdf'])
        scene = [baseline('gazebo.launch.py'), Node(
            package='gazebo_ros', executable='spawn_entity.py', name='spawn_pedestrian',
            arguments=['-file', pedestrian, '-entity', 'pedestrian_1', '-x', '-2.0', '-y', '1.9'],
            output='screen')]
    settings = {'use_sim_time': LaunchConfiguration('use_sim_time'), 'people': count}
    if warehouse:
        settings['model_folder'] = str(folder)
    return [
        *scene, *spawn_robot(context, warehouse),
        Node(
            package='s3_pedestrian', executable='tracks.py', output='screen',
            parameters=[settings]),
        TimerAction(period=5.0, actions=[
            OpaqueFunction(function=start_nav2, args=[warehouse, count],
                           condition=IfCondition(LaunchConfiguration('nav2'))),
        ]),
    ]


def description(warehouse):
    args = [
        DeclareLaunchArgument('gui', default_value='true', description='Show Gazebo client.'),
        DeclareLaunchArgument('nav2', default_value='true', description='Start Nav2 after spawn.'),
        DeclareLaunchArgument('rviz', default_value='true', description='Show RViz with Nav2.'),
        DeclareLaunchArgument('rviz_overlays', default_value='',
                              description='Optional YAML list of additional RViz displays.'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
    ]
    if warehouse:
        args.append(DeclareLaunchArgument(
            'people', default_value=str(len(ROUTES)), description='Number of workers (1 to 10).'))
    return LaunchDescription([*args, OpaqueFunction(function=start_scene, args=[warehouse])])
