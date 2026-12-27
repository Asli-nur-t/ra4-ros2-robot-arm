"""Asama 3: RA4 Rover ile bilinen pozla 2D doluluk izgarasi haritalama.

Baslatilanlar:
  1. Gazebo: odali/koridorlu daire (worlds/ra4_apartment.sdf; kendi tasarimimiz)
  2. robot_state_publisher (ra4_rover URDF) ve robotun Gazebo'ya eklenmesi
  3. ros_gz_bridge: /clock, /scan, /ground_truth/odom, /odom, /cmd_vel, /joint_states
  4. occupancy_mapper (kendi haritalama dugumumuz) -> /map
  5. ground_truth_tf (map -> base_link, RViz icin) ve RViz
  6. (istege bagli) ros2 bag kaydi: parametre karsilastirmasi icin ayni surus tekrar kullanilir

Surus (ayri terminalde):
  ros2 run teleop_twist_keyboard teleop_twist_keyboard

Kullanim:
  ros2 launch ra4_mapping mapping.launch.py
  ros2 launch ra4_mapping mapping.launch.py record:=true          # surusu kaydet
  ros2 launch ra4_mapping mapping.launch.py gui:=false            # Gazebo penceresiz (hizli)
  ros2 launch ra4_mapping mapping.launch.py params_file:=/yol/mapper.yaml
"""
import datetime
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, GroupAction,
                            IncludeLaunchDescription, OpaqueFunction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

ROBOT = 'ra4_rover'


def _truthy(text: str) -> bool:
    return text.strip().lower() in ('1', 'true', 'yes', 'on')


def _setup(context, share):
    from ra4_mapping.layout import load_layout
    layout = load_layout(os.path.join(share, 'worlds', 'apartment.layout.yaml'))
    world = os.path.join(share, 'worlds', f'{layout.name}.sdf')
    gui = _truthy(LaunchConfiguration('gui').perform(context))
    params_file = os.path.realpath(os.path.expanduser(
        LaunchConfiguration('params_file').perform(context)))
    if not os.path.isfile(params_file):
        raise RuntimeError(f'params_file bulunamadi: {params_file}')
    sx, sy, syaw = layout.robot_start

    gazebo = GroupAction([IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': ('' if gui else '-s ') + f'-r -v2 {world}',
                          'on_exit_shutdown': 'true'}.items())], scoped=True)

    actions = [
        gazebo,
        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-topic', 'robot_description', '-name', ROBOT, '-world', layout.name,
                        '-x', f'{sx}', '-y', f'{sy}', '-z', '0.06', '-Y', f'{syaw}']),
        Node(package='ra4_mapping', executable='occupancy_mapper',
             parameters=[params_file], output='screen'),
    ]
    if _truthy(LaunchConfiguration('record').perform(context)):
        out = os.path.expanduser('~/ra4_results/mapping')
        os.makedirs(out, exist_ok=True)
        name = 'surus_' + datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
        actions.append(ExecuteProcess(
            cmd=['ros2', 'bag', 'record', '-o', os.path.join(out, name), '--topics',
                 '/scan', '/ground_truth/odom', '/odom', '/cmd_vel'],
            output='screen'))
    return actions


def generate_launch_description():
    share = get_package_share_directory('ra4_mapping')
    xacro_file = os.path.join(share, 'urdf', 'ra4_rover.urdf.xacro')
    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='Gazebo penceresi'),
        DeclareLaunchArgument('rviz', default_value='true', description='RViz penceresi'),
        DeclareLaunchArgument('record', default_value='false',
                              description='/scan ve gercek pozu ~/ra4_results/mapping altina kaydet'),
        DeclareLaunchArgument('params_file',
                              default_value=os.path.join(share, 'config', 'mapper.yaml'),
                              description='haritalama parametreleri'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
             output='screen'),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             parameters=[{'config_file': os.path.join(share, 'config', 'bridge.yaml'),
                          'use_sim_time': True}],
             output='screen'),
        Node(package='ra4_mapping', executable='ground_truth_tf', output='screen'),
        Node(package='rviz2', executable='rviz2', output='screen',
             arguments=['-d', os.path.join(share, 'rviz', 'mapping.rviz')],
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(LaunchConfiguration('rviz'))),
        OpaqueFunction(function=_setup, args=[share]),
    ])

