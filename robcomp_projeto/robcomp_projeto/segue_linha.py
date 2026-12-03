"""Acao segue-linha (APS 7) com bifurcacao e condicao de parada."""
import math

from robcomp_projeto.base_action import Acao
from robcomp_projeto.planejador import normaliza
from robcomp_projeto.visao import escolhe_traco


class SegueLinha(Acao):
    """modo 'ida': para depois de atravessar a porta do labirinto, vista pelo laser.
    modo 'volta': para quando chega a regiao inicial ou a linha acaba."""

    DIST_OBSTACULO_M = 0.22    # algo mais perto que isso a frente: espera
    CICLOS_PORTA = 3           # vezes seguidas que a porta precisa ser vista
    DIST_PORTA_M = 0.6         # so marca a porta se ela estiver mais perto que isso
    ANDA_ANTES_PORTA_M = 0.8
    ANDA_ANTES_REGIAO_M = 0.5
    ANDA_ANTES_FIM_M = 1.0
    FATOR_VEL_MIN = 0.35       # menor fracao da velocidade nas curvas

    def __init__(self, percepcao):
        super().__init__('segue_linha', percepcao)
        self.par = self.cfg['linha']
        self.state_machine.update({
            'seguir': self.seguir, 'entrar': self.entrar,
            'alinhar_fim': self.alinhar_fim, 'avancar_fim': self.avancar_fim})

    def reset(self, modo, regiao=None):
        self.modo = modo
        self.regiao = regiao                 # (x, y) da largada no mapa, se conhecida
        self.pref = self.par['preferencia_' + modo]
        # Na ida, a preferencia so vale na bifurcacao da largada; depois de
        # `troca_preferencia_m` o robo segue reto (ex.: atravessa o cruzamento em "+").
        self.pref_depois = self.par.get('preferencia_%s_depois' % modo)
        self.cx_anterior = None
        self.ang_anterior = 0.0
        self.giro = self.par['giro_busca']
        self.t_visto = None
        self.n_porta = 0
        self.porta = None                    # (x, y, direcao) da porta na odometria
        self.inicio = self.p.odom
        self.inicia('seguir')

    def distancia_andada(self):
        return math.hypot(self.p.odom[0] - self.inicio[0], self.p.odom[1] - self.inicio[1])

    def na_regiao(self):
        pose = self.p.pose()
        if self.regiao is None or pose is None:
            return False
        return math.hypot(pose[0] - self.regiao[0], pose[1] - self.regiao[1]) < self.par['raio_regiao']

    def seguir(self):
        self.twist.linear.x = self.twist.angular.z = 0.0
        if self.p.leituras is None or self.p.odom is None:
            return
        if self.inicio is None:
            self.inicio = self.p.odom
        if self.modo == 'ida':
            vista = self.p.porta_a_frente()
            self.n_porta = self.n_porta + 1 if vista is not None else 0
            if self.n_porta >= self.CICLOS_PORTA and vista[0] < self.DIST_PORTA_M \
                    and self.distancia_andada() > self.ANDA_ANTES_PORTA_M:
                self.marca_porta(vista)
                self.muda('entrar')
                return
        elif self.na_regiao() and self.distancia_andada() > self.ANDA_ANTES_REGIAO_M:
            self.get_logger().info('Dentro da regiao inicial.')
            self.termina()
            return

        if self.pref_depois and self.pref != self.pref_depois \
                and self.distancia_andada() > self.par.get('troca_preferencia_m', 0.0):
            self.get_logger().info('Preferencia da linha: %s -> %s.' % (self.pref, self.pref_depois))
            self.pref = self.pref_depois

        if not self.p.carregando and self.p.dist(0, 15) < self.DIST_OBSTACULO_M:
            return                           # algo na frente: espera

        if not self.p.tem_imagem():          # sem camera: parado
            self.get_logger().warn('Sem imagem da camera; parado.', throttle_duration_sec=2.0)
            return
        centro = self.p.img_w / 2
        x_anterior = centro if self.cx_anterior is None else self.cx_anterior
        forma = (self.p.img_h, self.p.img_w)
        traco = escolhe_traco(self.p.tracos, x_anterior, self.pref, forma,
                              self.par['y_ramo'] * self.p.img_h)
        agora = self.agora()
        if traco is None:
            self.sem_linha(agora)
            return

        erro = (centro - traco[0]) / centro  # linha a esquerda -> gira a esquerda
        self.cx_anterior = traco[0]
        self.t_visto = agora
        self.odom_visto = self.p.odom
        self.giro = math.copysign(self.par['giro_busca'], erro)
        limite = self.par['ang_max']
        self.ang_anterior = max(-limite, min(limite, self.par['kp'] * erro))
        self.twist.angular.z = self.ang_anterior
        self.twist.linear.x = self.par['vel'] * max(self.FATOR_VEL_MIN, 1.0 - abs(erro))

    def sem_linha(self, agora):
        if self.t_visto is None:             # ainda nao viu: procura girando
            self.twist.angular.z = self.giro
            return
        parado = agora - self.t_visto
        if parado < self.par['tempo_vao']:     # vao do tracejado
            self.twist.linear.x = self.par['vel']
            self.twist.angular.z = self.par['fator_vao'] * self.ang_anterior
            return
        self.cx_anterior = None              # perdeu de vez: aceita a linha no centro
        if self.modo == 'volta' and parado > self.par['tempo_fim'] \
                and self.distancia_andada() > self.ANDA_ANTES_FIM_M:
            self.get_logger().info('A linha de volta acabou.')
            self.muda('alinhar_fim')
        else:
            self.twist.angular.z = self.giro

    def alinhar_fim(self):
        """Volta a apontar para onde a linha ia."""
        erro = normaliza(self.odom_visto[2] + self.ang_anterior - self.p.odom[2])
        self.twist.linear.x = 0.0
        if abs(erro) < 0.06:
            self.muda('avancar_fim')
            return
        self.twist.angular.z = math.copysign(max(0.1, min(0.5, 1.5 * abs(erro))), erro)

    def avancar_fim(self):
        """A camera deixa de ver a linha antes de o robo chegar ao fim dela."""
        andado = math.hypot(self.p.odom[0] - self.odom_visto[0], self.p.odom[1] - self.odom_visto[1])
        self.twist.angular.z = 0.0
        if andado >= self.par['avanco_fim'] or self.na_regiao() or \
                (not self.p.carregando and self.p.dist(0, 15) < 0.25):
            self.termina()
            return
        self.twist.linear.x = 0.08

    def marca_porta(self, vista):
        """Guarda o meio da porta e a direcao de entrada no referencial da odometria."""
        x, y, yaw = self.p.odom
        self.porta = (x + vista[0] * math.cos(yaw) - vista[1] * math.sin(yaw),
                      y + vista[0] * math.sin(yaw) + vista[1] * math.cos(yaw),
                      yaw + self.p.orientacao_paredes())

    def entrar(self):
        """Segue a reta que passa pelo meio da porta ate `avanco_entrada` depois dela."""
        vista = self.p.porta_a_frente()
        if vista is not None and vista[0] > 0.25:
            self.marca_porta(vista)          # refina enquanto ainda esta de frente
        px, py, ang = self.porta
        dx, dy = self.p.odom[0] - px, self.p.odom[1] - py
        passou = dx * math.cos(ang) + dy * math.sin(ang)      # negativo antes da porta
        lado = -dx * math.sin(ang) + dy * math.cos(ang)
        self.twist.linear.x = self.twist.angular.z = 0.0
        if passou >= self.par['avanco_entrada'] or (passou > 0.1 and self.p.dist(0, 15) < 0.22):
            self.termina()
            return
        # mira um ponto da reta 0,25 m adiante
        erro = normaliza(ang + math.atan2(-lado, 0.25) - self.p.odom[2])
        self.twist.angular.z = max(-0.5, min(0.5, 1.5 * erro))
        if abs(erro) < 0.5 and self.p.dist(0, 12) > 0.18:
            self.twist.linear.x = 0.08


class Alinha(Acao):
    """Gira no lugar por um angulo relativo, medido na odometria."""

    def __init__(self, percepcao):
        super().__init__('alinha', percepcao)
        self.state_machine['girar'] = self.girar

    def reset(self, angulo):
        self.alvo = normaliza(self.p.odom[2] + angulo)
        self.inicia('girar')

    def girar(self):
        erro = normaliza(self.alvo - self.p.odom[2])
        if abs(erro) < 0.03:
            self.termina()
            return
        self.twist.angular.z = math.copysign(max(0.08, min(0.6, 1.5 * abs(erro))), erro)
