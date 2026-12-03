"""Simulacao da pista 26B, com ou sem janela e com pose inicial escolhida.

ros2 launch robcomp_projeto sim.launch.py inicio:=entrada gui:=false
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# (x, y, yaw) no mundo da pista 26B
INICIOS = {
    # Convencao do professor (models/Walls/casa26B/model.sdf): entrada A0 (oeste),
    # saida D0 (leste).
    'regiao': ('1.40', '2.75', '3.14'),        # bifurcacao do alto, virado para a linha de ida (oeste)
    'entrada': ('-1.30', '-0.65', '-1.57'),    # porta A0 (oeste), virado para dentro
    'saida': ('1.50', '-0.35', '1.57'),        # porta D0 (leste), virado para fora
    'lab_cima': ('0.10', '-0.30', '0.0'),      # so no lab_real.world
    'lab_baixo': ('0.10', '-3.32', '0.0'),
    'beco': ('-0.45', '-1.60', '1.57'),
    'dentro': ('0.55', '-1.95', '1.57'),       # sala leste (C1), virado para o norte
}


def monta(context):
    gz = os.path.join(get_package_share_directory('gazebo_ros'), 'launch')
    sim = get_package_share_directory('my_gazebo')
    mundo = LaunchConfiguration('mundo').perform(context)
    if not os.path.isabs(mundo):
        local = os.path.join(get_package_share_directory('robcomp_projeto'), 'worlds', mundo)
        mundo = local if os.path.exists(local) else os.path.join(sim, 'worlds', mundo)
    x, y, yaw = INICIOS[LaunchConfiguration('inicio').perform(context)]

    def inclui(pasta, arquivo, **args):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pasta, arquivo)),
            launch_arguments=args.items())

    acoes = [
        inclui(gz, 'gzserver.launch.py', world=mundo),
        inclui(os.path.join(sim, 'launch'), 'robot_state_publisher.launch.py', use_sim_time='true'),
        inclui(os.path.join(sim, 'launch'), 'spawn_turtlebot3.launch.py',
               x_pose=x, y_pose=y, yaw_pose=yaw),
        Node(package='apriltag_ros', executable='apriltag_node', name='apriltag_node',
             remappings=[('image_rect', '/camera/image_raw'),
                         ('camera_info', '/camera/camera_info')],
             parameters=[{'use_sim_time': True}]),
        Node(package='gazebo_aux', executable='april_tag', name='april_tag',
             parameters=[{'use_sim_time': True}]),
    ]
    if LaunchConfiguration('gui').perform(context) == 'true':
        acoes.append(inclui(gz, 'gzclient.launch.py'))
    return acoes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mundo', default_value='pista26B.world'),
        DeclareLaunchArgument('inicio', default_value='regiao'),
        DeclareLaunchArgument('gui', default_value='true'),
        OpaqueFunction(function=monta),
    ])
