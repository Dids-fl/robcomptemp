"""Mixin da garra (APS 7). Aqui o comando NAO bloqueia: quem chama espera pelo
relogio, dentro da maquina de estados, para o laser e o SLAM continuarem vivos."""
from std_msgs.msg import Float64


class Garra:
    COMANDOS = {
        'abrir': ('garra_pub', -1.0),
        'fechar': ('garra_pub', 0.0),
        'cima': ('ombro_pub', 1.5),
        'frente': ('ombro_pub', 0.0),
        'baixo': ('ombro_pub', -1.0),
    }

    def __init__(self, tempo=2.0):
        self.tempo_garra = tempo
        self.ombro_pub = self.create_publisher(Float64, '/joint1_position_controller/command', 10)
        self.garra_pub = self.create_publisher(Float64, '/joint2_position_controller/command', 10)
        self._fila = []
        self._libera = 0.0

    def controla_garra(self, comando):
        if comando not in self.COMANDOS:
            raise ValueError(f'Comando invalido: {comando!r}')
        pub, valor = self.COMANDOS[comando]
        getattr(self, pub).publish(Float64(data=valor))
        self.get_logger().info(f'garra: {comando}')

    def sequencia_garra(self, comandos):
        self._fila = list(comandos)
        self._libera = self.agora()

    def sequencia_pronta(self):
        """Chamada a cada ciclo; manda o proximo comando quando o tempo passa."""
        if self.agora() < self._libera:
            return False
        if self._fila:
            self.controla_garra(self._fila.pop(0))
            self._libera = self.agora() + self.tempo_garra
            return False
        return True
