"""Acao Navegador: GoTo (APS 8) seguindo um caminho planejado com A* no /map."""
import math

from robcomp_projeto.base_action import Acao
from robcomp_projeto.planejador import normaliza


class Navegador(Acao):
    REPLANEJA = 1.0    # s
    DESISTE = 8.0      # s sem caminho
    TRAVADO = 6.0      # s sem progresso
    MAX_RECUOS = 3
    RECUO_M = 0.12
    VEL_RECUO = -0.06          # m/s
    ERRO_PARA_ANDAR = 0.7      # rad: mais torto que isso, so gira
    TOL_FIM_M = 0.45           # o fim da rota tem que estar perto do destino
    TOL_YAW = 0.06             # rad

    def __init__(self, percepcao):
        super().__init__('navegador', percepcao)
        self.par = self.cfg['nav']
        self.caminho = []
        self.state_machine.update({
            'seguir': self.seguir, 'alinhar': self.alinhar, 'recuar': self.recuar})

    def reset(self, destino, yaw=None, tol=None, desconhecido_ok=False):
        self.destino = destino
        self.yaw = yaw
        self.tol = tol or self.par['tol']
        self.desconhecido_ok = desconhecido_ok
        self.caminho = []
        self.t_plano = -1e9
        self.t_com_caminho = self.agora()
        self.ultima = None
        self.t_progresso = self.agora()
        self.recuos = 0
        self.inicia('seguir')

    def planeja(self, pose):
        agora = self.agora()
        if agora - self.t_plano < self.REPLANEJA:
            return
        self.t_plano = agora
        mapa = self.p.mapa()
        novo = None
        if mapa is not None:
            novo = mapa.caminho(pose[0], pose[1], self.destino, self.desconhecido_ok)
        if novo:
            self.caminho = novo
            self.t_com_caminho = agora
        else:
            self.caminho = []

    def seguir(self):
        self.twist.linear.x = self.twist.angular.z = 0.0
        pose = self.p.pose()
        if pose is None:
            return
        self.planeja(pose)
        if not self.caminho:
            if self.agora() - self.t_com_caminho > self.DESISTE:
                self.get_logger().warn('Sem caminho ate o destino.')
                self.termina('falha')
            return

        x, y, yaw = pose
        fim = self.caminho[-1]
        falta = math.hypot(fim[0] - x, fim[1] - y)
        # `fim` pode ser so a borda do mapa ou a celula livre mais proxima: so vale
        # como chegada se estiver mesmo perto do destino pedido
        if falta < self.tol and math.hypot(
                fim[0] - self.destino[0], fim[1] - self.destino[1]) < max(self.TOL_FIM_M, self.tol):
            if self.yaw is None:
                self.termina()
            else:
                self.muda('alinhar')
            return

        # progresso: se a pose quase nao muda, recua e tenta de novo
        if self.ultima is None or math.hypot(x - self.ultima[0], y - self.ultima[1]) > 0.05 \
                or abs(normaliza(yaw - self.ultima[2])) > 0.3:
            self.ultima = pose
            self.t_progresso = self.agora()
        elif self.agora() - self.t_progresso > self.TRAVADO:
            self.recuos += 1
            if self.recuos > self.MAX_RECUOS:
                self.get_logger().warn('Travado.')
                self.termina('falha')
            else:
                self.inicio_recuo = self.p.odom
                self.t_recuo = self.agora()
                self.muda('recuar')
            return

        # ponto do caminho a uma distancia `lookahead` a frente do mais proximo
        dists = [math.hypot(px - x, py - y) for px, py in self.caminho]
        indice = dists.index(min(dists))
        while indice < len(self.caminho) - 1 and dists[indice] < self.par['lookahead']:
            indice += 1
        alvo = self.caminho[indice]
        erro = normaliza(math.atan2(alvo[1] - y, alvo[0] - x) - yaw)
        limite = self.par['ang_max']
        self.twist.angular.z = max(-limite, min(limite, self.par['kp_ang'] * erro))
        if abs(erro) < self.ERRO_PARA_ANDAR:  # so anda se estiver apontado
            vel = self.par['vel'] * math.cos(erro) ** 2
            vel = min(vel, max(0.05, 0.8 * falta))
            frente = math.inf if self.p.carregando else self.p.dist(0, 20)
            if frente < self.par['dist_freio']:
                vel = 0.0
            elif frente < 2 * self.par['dist_freio']:
                vel *= 0.5
            self.twist.linear.x = vel

    def alinhar(self):
        pose = self.p.pose()
        erro = normaliza(self.yaw - pose[2])
        self.twist.linear.x = 0.0
        if abs(erro) < self.TOL_YAW:
            self.termina()
            return
        self.twist.angular.z = math.copysign(max(0.08, min(0.6, 1.5 * abs(erro))), erro)

    def recuar(self):
        andado = math.hypot(self.p.odom[0] - self.inicio_recuo[0], self.p.odom[1] - self.inicio_recuo[1])
        if andado > self.RECUO_M or self.p.dist(180, 25) < 0.18 or self.agora() - self.t_recuo > 4.0:
            self.ultima = None
            self.t_plano = -1e9
            self.muda('seguir')
            return
        self.twist.linear.x = self.VEL_RECUO
