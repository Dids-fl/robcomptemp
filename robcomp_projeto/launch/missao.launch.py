"""Cartographer + no da missao.

ros2 launch robcomp_projeto missao.launch.py numero:=5 ambiente:=real
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def monta(context):
    def v(nome):
        return LaunchConfiguration(nome).perform(context)
    sim = v('ambiente').startswith('sim')
    carto = os.path.join(get_package_share_directory('turtlebot3_cartographer'),
                         'launch', 'cartographer.launch.py')
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(carto),
            launch_arguments={'use_sim_time': str(sim).lower(),
                              'use_rviz': v('rviz'),
                              'cartographer_config_dir': os.path.join(
                                  get_package_share_directory('robcomp_projeto'), 'config'),
                              'configuration_basename': 'cartographer_labirinto.lua',
                              'resolution': '0.05'}.items()),
        Node(package='robcomp_projeto', executable='missao', output='screen', emulate_tty=True,
             parameters=[{'use_sim_time': sim, 'ambiente': v('ambiente'),
                          'numero': int(v('numero')), 'trecho': v('trecho'),
                          'mostrar': v('mostrar') == 'true',
                          'resultados': os.path.expanduser(v('resultados'))}]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('numero', default_value='5'),
        DeclareLaunchArgument('trecho', default_value='ida'),
        DeclareLaunchArgument('ambiente', default_value='real'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('mostrar', default_value='true'),
        DeclareLaunchArgument('resultados', default_value='~/resultados_projeto'),
        OpaqueFunction(function=monta),
    ])
