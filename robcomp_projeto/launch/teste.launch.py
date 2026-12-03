"""Testa uma missao no simulador com um comando so: Gazebo, garra simulada,
Cartographer, RViz e a missao, com o robo ja na posicao inicial certa.

ros2 launch robcomp_projeto teste.launch.py numero:=5
ros2 launch robcomp_projeto teste.launch.py numero:=3 trecho:=volta
ros2 launch robcomp_projeto teste.launch.py numero:=5 labirinto:=lab      (medidas do laboratorio)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# missao: (inicio, mundo, creeper x, creeper y)
PADRAO = (-1.15, -4.35)
TESTES = {
    '1': ('entrada', 'pista26B.world', *PADRAO),
    '2': ('entrada', 'pista26B.world', *PADRAO),
    '3': ('regiao', 'pista26B.world', *PADRAO),
    '3volta': ('saida', 'pista26B.world', *PADRAO),
    '4': ('regiao', 'pista26B.world', *PADRAO),
    '5': ('entrada', 'pista26B.world', *PADRAO),
    '6': ('entrada', 'pista26B.world', *PADRAO),
    '7': ('entrada', 'teste_tag.world', *PADRAO),
    '8': ('dentro', 'pista26B.world', *PADRAO),
    '9': ('regiao', 'teste_tag.world', *PADRAO),
    '9b': ('regiao', 'teste_resgate.world', 1.45, -2.35),
}
LAB = ('lab_cima', 'lab_real.world', 1.557, -0.586)   # so missoes 1, 2, 5, 6 e 7


def monta(context):
    def v(nome):
        return LaunchConfiguration(nome).perform(context)
    numero, trecho, lab = v('numero'), v('trecho'), v('labirinto') == 'lab'
    chave = '3volta' if numero == '3' and trecho == 'volta' else numero
    if lab and numero not in ('1', '2', '5', '6', '7'):
        raise RuntimeError('labirinto:=lab nao tem linha: use as missoes 1, 2, 5, 6 ou 7')
    inicio, mundo, cx, cy = LAB if lab else TESTES[chave]
    aqui = os.path.join(get_package_share_directory('robcomp_projeto'), 'launch')

    def inclui(arquivo, **args):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(aqui, arquivo)),
            launch_arguments=args.items())
    return [
        LogInfo(msg=f'Missao {chave}: robo em "{inicio}", mundo {mundo}. Comeca em 12 s.'),
        inclui('sim.launch.py', inicio=inicio, mundo=mundo, gui=v('gui')),
        Node(package='robcomp_projeto', executable='garra_simulada', output='screen',
             parameters=[{'x': float(cx), 'y': float(cy), 'ja_pegou': numero == '8'}]),
        TimerAction(period=12.0, actions=[inclui(
            'missao.launch.py', numero=numero[0], trecho=trecho,
            ambiente='sim_lab' if lab else 'sim', rviz=v('rviz'), mostrar=v('mostrar'),
            resultados='~/resultados_sim_lab' if lab else '~/resultados_sim')]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('numero', default_value='5'),
        DeclareLaunchArgument('trecho', default_value='ida'),
        DeclareLaunchArgument('labirinto', default_value='pista'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('mostrar', default_value='true'),
        OpaqueFunction(function=monta),
    ])
