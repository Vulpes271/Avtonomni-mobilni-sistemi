"""Complete workstation stack; robot drivers are optional and separate."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription,
    SetEnvironmentVariable, UnsetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('amsagv')
    namespace = LaunchConfiguration('ns')
    configuration = os.path.join(share, 'config', 'navigation.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('ns', default_value=os.environ.get('ROS_NAMESPACE', '/matic')),
        DeclareLaunchArgument('robot', default_value='false'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('drive', default_value='false'),
        DeclareLaunchArgument('localization', default_value='true'),
        # A VS Code Snap terminal may export its private GTK/GIO libraries.
        # Use the host Qt stack for these child processes, without changing
        # any desktop settings or the user's shell configuration.
        UnsetEnvironmentVariable('GTK_PATH'),
        UnsetEnvironmentVariable('GIO_MODULE_DIR'),
        UnsetEnvironmentVariable('GSETTINGS_SCHEMA_DIR'),
        SetEnvironmentVariable('XDG_CURRENT_DESKTOP', 'generic'),
        SetEnvironmentVariable('QT_QPA_PLATFORMTHEME', 'generic'),
        SetEnvironmentVariable('QT_STYLE_OVERRIDE', 'Fusion'),
        IncludeLaunchDescription(
            AnyLaunchDescriptionSource(os.path.join(share, 'launch', 'agv.launch.xml')),
            launch_arguments={'ns': namespace}.items(),
            condition=IfCondition(LaunchConfiguration('robot')),
        ),
        Node(package='amsagv', executable='localisation_gps', namespace=namespace,
             name='localisation', parameters=[configuration], output='screen',
             condition=IfCondition(LaunchConfiguration('localization'))),
        Node(package='amsagv', executable='path_planning', namespace=namespace,
             name='path_planning', output='screen'),
        Node(package='amsagv', executable='display', namespace=namespace,
             name='display', condition=IfCondition(LaunchConfiguration('gui')),
             output='screen'),
        Node(package='amsagv', executable='control_line', namespace=namespace,
             name='control_line', parameters=[configuration],
             condition=IfCondition(LaunchConfiguration('drive')), output='screen'),
        IncludeLaunchDescription(
            AnyLaunchDescriptionSource(os.path.join(share, 'launch', 'rviz.launch.xml')),
            launch_arguments={
                'ns': namespace,
                'rvizconfig': os.path.join(share, 'rviz', 'navigation.rviz'),
            }.items(), condition=IfCondition(LaunchConfiguration('rviz')),
        ),
    ])
