"""Acoes da garra: PegaCreeper (APS 7) e EntregaCreeper."""
import math

import numpy as np


from robcomp_projeto.base_action import Acao
from robcomp_projeto.garra import Garra


IDADE_IMAGEM_S = 0.5
GIRO_BUSCA_RAD_S = 0.3
PRAZO_BUSCA_S = 30.0
PRAZO_AVANCO_S = 20.0
DIFERENCA_M = 0.15          # salto na leitura que indica que o creeper sumiu
MARGEM_PREPARAR_M = 0.1
CEGO_MAX_M = 0.25
MAX_TENTATIVAS = 2
# Conferencia: creeper centralizado, baixo na imagem e perto = ficou no chao
ERRO_CHAO = 0.4
ALTURA_CHAO = 0.55          # fracao da altura da imagem
DIST_CHAO_M = 0.5


class PegaCreeper(Acao, Garra):
    def __init__(self, percepcao):
        Acao.__init__(self, 'pega_creeper', percepcao)
        Garra.__init__(self, self.cfg['garra']['tempo'])
        self.par = self.cfg['creeper']
        self.state_machine.update({
            'centralizar': self.centralizar, 'aproximar': self.aproximar,
            'preparar': self.preparar, 'avancar': self.avancar, 'cego': self.cego,
            'pegar': self.pegar, 'conferir': self.conferir})

    def reset(self, cor=None):
        self.cor = cor
        self.menor = np.inf
        self.girado_desde = self.agora()
        self.tentativas = 0
        self.inicia('centralizar')

    # ---------------------------------------------------------------- medidas
    def alvo(self):
        """Maior bloco da cor procurada visto agora."""
        if self.agora() - self.p.t_img > IDADE_IMAGEM_S:
            return None
        for creeper in self.p.creepers:
            if self.cor is None or creeper['cor'] == self.cor:
                return creeper
        return None

    def distancia(self, creeper):
        """Laser a frente. Se ele nao enxergar o creeper (baixo demais), usa a
        altura do bloco na imagem."""
        laser = self.p.dist(0, self.par['graus_frente'])
        if self.par['usar_altura'] and creeper is not None and not creeper['cortado']:
            visual = creeper['dist'] + self.cfg['camera']['avanco']
            if laser > visual + DIFERENCA_M:
                return visual
        return laser

    def corrige(self, creeper):
        limite = self.par['ang_max']
        self.twist.angular.z = max(-limite, min(limite, self.par['kp'] * creeper['erro']))

    def control(self):
        """Sem imagem recente nao da para mirar: fica parado ate ela voltar."""
        if self.robot_state in ('centralizar', 'aproximar', 'avancar') and not self.p.tem_imagem():
            self.get_logger().warn('Sem imagem da camera; parado.', throttle_duration_sec=2.0)
            self.twist.linear.x = self.twist.angular.z = 0.0
            self.cmd_vel_pub.publish(self.twist)
            return
        super().control()

    # ---------------------------------------------------------------- estados
    def centralizar(self):
        self.twist.linear.x = self.twist.angular.z = 0.0
        creeper = self.alvo()
        if creeper is None:
            self.twist.angular.z = GIRO_BUSCA_RAD_S
            if self.agora() - self.girado_desde > PRAZO_BUSCA_S:
                self.termina('falha')
            return
        self.girado_desde = self.agora()
        self.corrige(creeper)
        if abs(creeper['erro']) < self.par['tolerancia']:
            self.muda('aproximar')

    def aproximar(self):
        self.twist.linear.x = self.twist.angular.z = 0.0
        creeper = self.alvo()
        if creeper is None:
            self.muda('centralizar')
            return
        if self.distancia(creeper) < self.par['dist_preparar']:
            self.sequencia_garra(['frente', 'abrir'])
            self.muda('preparar')
            return
        self.corrige(creeper)
        self.twist.linear.x = self.par['vel_aproxima']

    def preparar(self):
        self.twist.linear.x = self.twist.angular.z = 0.0
        if self.sequencia_pronta():
            self.menor = np.inf
            self.t_avanco = self.agora()
            self.muda('avancar')

    def avancar(self):
        self.twist.linear.x = self.twist.angular.z = 0.0
        creeper = self.alvo()
        dist = self.distancia(creeper)
        self.menor = min(self.menor, dist)
        if dist < self.par['dist_pegar']:
            self.sequencia_garra(['fechar', 'cima'])
            self.muda('pegar')
            return
        sumiu = (creeper is None or creeper['cortado']) and dist > self.menor + DIFERENCA_M
        if sumiu and self.menor < self.par['dist_preparar'] + MARGEM_PREPARAR_M:
            # nem laser nem camera medem mais: completa pela odometria
            self.falta = max(0.0, min(self.menor - self.par['dist_pegar'], CEGO_MAX_M))
            self.inicio = self.p.odom
            self.muda('cego')
            return
        if self.agora() - self.t_avanco > PRAZO_AVANCO_S:
            self.termina('falha')
            return
        if creeper is not None:
            self.corrige(creeper)
        self.twist.linear.x = self.par['vel_final']

    def cego(self):
        andado = math.hypot(self.p.odom[0] - self.inicio[0], self.p.odom[1] - self.inicio[1])
        self.twist.linear.x = self.par['vel_final']
        if andado >= self.falta:
            self.twist.linear.x = 0.0
            self.sequencia_garra(['fechar', 'cima'])
            self.muda('pegar')

    def pegar(self):
        self.twist.linear.x = self.twist.angular.z = 0.0
        if self.sequencia_pronta():
            self.muda('conferir')

    def conferir(self):
        """Depois de levantar, o creeper nao pode continuar no chao a frente."""
        creeper = self.alvo()
        no_chao = False
        if creeper is not None and not creeper['cortado']:
            _, y, _, h = creeper['caixa']
            centralizado = abs(creeper['erro']) < ERRO_CHAO
            embaixo = y + h > ALTURA_CHAO * self.p.img_h
            perto = creeper['dist'] < DIST_CHAO_M
            no_chao = centralizado and embaixo and perto
        if no_chao and self.tentativas < MAX_TENTATIVAS:
            self.tentativas += 1
            self.get_logger().warn('O creeper continua no chao; tentando de novo.')
            self.sequencia_garra(['frente', 'abrir'])
            self.girado_desde = self.agora()
            self.muda('centralizar')
            return
        if no_chao:
            self.termina('falha')
            return
        self.p.carregando = True
        self.termina()


class EntregaCreeper(Acao, Garra):
    """Abaixa, solta, recua e termina com a garra abaixada e fechada."""

    RECUO_M = 0.15
    VEL_RECUO = -0.06       # m/s
    DIST_ATRAS_M = 0.15     # para se houver algo mais perto que isso atras

    def __init__(self, percepcao):
        Acao.__init__(self, 'entrega_creeper', percepcao)
        Garra.__init__(self, self.cfg['garra']['tempo'])
        self.state_machine.update({
            'soltar': self.soltar, 'recuar': self.recuar, 'fechar': self.fechar})

    def reset(self):
        self.sequencia_garra(['frente', 'abrir'])
        self.inicia('soltar')

    def soltar(self):
        if self.sequencia_pronta():
            self.p.carregando = False
            self.inicio = self.p.odom
            self.muda('recuar')

    def recuar(self):
        andado = math.hypot(self.p.odom[0] - self.inicio[0], self.p.odom[1] - self.inicio[1])
        self.twist.linear.x = self.VEL_RECUO
        if andado >= self.RECUO_M or self.p.dist(180, 20) < self.DIST_ATRAS_M:
            self.twist.linear.x = 0.0
            self.sequencia_garra(['fechar', 'baixo'])
            self.muda('fechar')

    def fechar(self):
        if self.sequencia_pronta():
            self.termina()
