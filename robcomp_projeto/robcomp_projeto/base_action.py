"""No base das acoes: mesma ideia do base_action.py do modulo 3."""
from geometry_msgs.msg import Twist
from rclpy.node import Node


class Acao(Node):
    """Comeca em 'done'; reset() inicia; 'stop' zera a velocidade e volta a 'done'.

    Ao terminar, `resultado` diz ao cliente como acabou ('ok' ou 'falha').
    So a acao que esta rodando tem timer, entao so ela publica em /cmd_vel.
    """

    PERIODO = 0.1

    def __init__(self, nome, percepcao):
        super().__init__(nome)
        self.p = percepcao
        self.cfg = percepcao.cfg
        self.timer = None
        self.twist = Twist()
        self.resultado = None
        self.robot_state = 'done'
        self.state_machine = {'stop': self.stop, 'done': self.done}
        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)

    def agora(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def inicia(self, estado):
        self.twist = Twist()
        self.resultado = None
        self.robot_state = estado
        if self.timer is None:
            self.timer = self.create_timer(self.PERIODO, self.control)

    def muda(self, estado):
        self.get_logger().info(f'{self.robot_state} -> {estado}')
        self.robot_state = estado
        self.twist = Twist()

    def termina(self, resultado='ok'):
        self.resultado = resultado
        self.robot_state = 'stop'
        self.twist = Twist()

    def cancela(self):
        """Interrompe a acao por fora."""
        if self.robot_state != 'done':
            self.termina('cancelada')
            self.control()

    def stop(self):
        self.twist = Twist()
        if self.timer is not None:
            self.timer.cancel()
            self.destroy_timer(self.timer)
            self.timer = None
        self.robot_state = 'done'

    def done(self):
        self.twist = Twist()

    def sem_sensores(self):
        """Laser ou odometria velhos: publica parada e nao roda o estado."""
        if self.robot_state in ('stop', 'done') or self.p.sensores_ok():
            return False
        self.get_logger().warn('Laser ou odometria sem atualizar; parado.',
                               throttle_duration_sec=2.0)
        self.cmd_vel_pub.publish(Twist())
        return True

    def control(self):
        if self.sem_sensores():
            return
        self.state_machine[self.robot_state]()
        self.cmd_vel_pub.publish(self.twist)
