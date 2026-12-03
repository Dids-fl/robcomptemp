"""So para testes no Gazebo: o robo simulado nao tem garra movel. Quando a garra
fecha com um creeper logo a frente, remove o creeper do mundo ("pegou")."""
import math

import rclpy
from gazebo_msgs.srv import DeleteEntity
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Float64

from robcomp_projeto.percepcao import yaw_de


class GarraSimulada(Node):
    def __init__(self):
        super().__init__('garra_simulada')
        self.declare_parameter('modelo', 'creeper_verde_11')
        self.declare_parameter('x', -1.15)
        self.declare_parameter('y', -4.35)
        # missao 8: o creeper ja comeca na garra (o robo simulado nao tem garra)
        self.declare_parameter('ja_pegou', False)
        self.pose = None
        self.aberta = False
        self.create_subscription(Odometry, '/odom', self.odom_cb, 10)
        self.create_subscription(Float64, '/joint2_position_controller/command', self.garra_cb, 10)
        self.cli = self.create_client(DeleteEntity, '/delete_entity')
        if self.get_parameter('ja_pegou').value:
            self.timer = self.create_timer(1.0, self.remove_no_inicio)

    def remove_no_inicio(self):
        if self.cli.service_is_ready():
            self.cli.call_async(DeleteEntity.Request(name=self.get_parameter('modelo').value))
            self.get_logger().info('Creeper retirado do mundo: a missao 8 comeca com ele na garra')
            self.timer.cancel()

    def odom_cb(self, msg):
        p = msg.pose.pose
        self.pose = (p.position.x, p.position.y, yaw_de(p.orientation))

    def garra_cb(self, msg):
        if msg.data < -0.5:
            self.aberta = True
            return
        if not self.aberta or self.pose is None:
            return
        self.aberta = False
        x, y, yaw = self.pose
        dx = self.get_parameter('x').value - x
        dy = self.get_parameter('y').value - y
        frente = dx * math.cos(yaw) + dy * math.sin(yaw)
        lado = -dx * math.sin(yaw) + dy * math.cos(yaw)
        self.get_logger().info(f'garra fechou: creeper a {frente:.2f} m a frente, {lado:.2f} m de lado')
        if 0.08 < frente < 0.30 and abs(lado) < 0.06:
            self.cli.call_async(DeleteEntity.Request(name=self.get_parameter('modelo').value))
            self.get_logger().info('PEGOU')


def main(args=None):
    rclpy.init(args=args)
    rclpy.spin(GarraSimulada())


if __name__ == '__main__':
    main()
