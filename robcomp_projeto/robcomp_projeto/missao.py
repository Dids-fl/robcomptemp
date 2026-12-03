"""No principal: executa a missao escolhida como uma lista de etapas.

ros2 launch robcomp_projeto missao.launch.py numero:=9 ambiente:=real
"""
import math
import os
import time

import cv2
import rclpy
import yaml
from geometry_msgs.msg import Point, Twist
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray

from robcomp_projeto.coleta import EntregaCreeper, PegaCreeper
from robcomp_projeto.explorador import Explorador
from robcomp_projeto.navegador import Navegador
from robcomp_projeto.percepcao import Percepcao
from robcomp_projeto.planejador import normaliza
from robcomp_projeto.segue_linha import Alinha, SegueLinha

MISSOES = {
    1: ['entrada', 'ir_saida'],
    2: ['entrada', 'ir_creeper', 'pegar', 'ir_saida'],
    3: ['linha_ida'],
    4: ['linha_ida', 'entrada', 'ir_creeper', 'pegar', 'ir_saida', 'linha_volta', 'entregar'],
    5: ['entrada', 'explorar_saida'],
    6: ['entrada', 'explorar_creeper', 'pegar'],
    7: ['entrada', 'explorar_tag'],
    8: ['dentro', 'explorar_saida', 'linha_volta', 'entregar'],
    9: ['linha_ida', 'entrada', 'explorar_creeper', 'pegar', 'explorar_tag', 'explorar_saida',
        'linha_volta', 'entregar'],
    # missao 3, segunda demonstracao: ros2 launch ... numero:=3 trecho:=volta
    '3volta': ['linha_volta'],
}


DIST_CREEPER_M = (0.42, 0.50, 0.60, 0.70)   # distancias testadas em volta do creeper
DIRECOES_CREEPER = 36                       # uma a cada 10 graus
RAIO_CREEPER_M = 0.05
FOLGA_CREEPER_M = 0.12
PESO_LONGE_PAREDE = 1.5
TOL_APROXIMA_M = 0.10
TOL_SAIDA_M = 0.15
TOL_REGIAO_M = 0.20
TOL_VER_CREEPER_M = 0.60
CORREDOR_MAX_M = 1.2                        # soma esquerda + direita para ser corredor
MAX_TENTATIVAS = 3


class Missao(Node):
    def __init__(self, percepcao):
        super().__init__('missao')
        self.declare_parameter('numero', 5)
        self.declare_parameter('trecho', 'ida')
        self.declare_parameter('resultados', os.path.expanduser('~/resultados_projeto'))
        n = self.get_parameter('numero').value
        if n == 3 and self.get_parameter('trecho').value == 'volta':
            n = '3volta'
        self.numero = n
        self.etapas = list(MISSOES[n])
        self.pasta = self.get_parameter('resultados').value
        os.makedirs(self.pasta, exist_ok=True)

        self.p = percepcao
        self.cfg = percepcao.cfg['linha']
        self.linha = SegueLinha(percepcao)
        self.alinha = Alinha(percepcao)
        self.nav = Navegador(percepcao)
        self.exp = Explorador(percepcao, self.nav)
        self.pega = PegaCreeper(percepcao)
        self.entrega = EntregaCreeper(percepcao)
        self.nos = [self.linha, self.alinha, self.nav, self.exp, self.pega, self.entrega]

        self.acao = None          # acao em execucao
        self.ao_terminar = None
        self.indice = -1
        self.regiao = None        # largada, se a missao comeca na regiao inicial
        self.no_labirinto = False
        self.tentativas = 0
        self.terminou = False
        self.conhecido = self.le_conhecido()
        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.marc_pub = self.create_publisher(MarkerArray, '/projeto/marcadores', 10)
        self.timer = self.create_timer(0.1, self.control)
        self.timer_marc = self.create_timer(1.0, self.publica_marcadores)
        self.get_logger().info(f'Missao {n}: {" -> ".join(self.etapas)}')

    # ------------------------------------------------------------- etapas
    def control(self):
        if self.terminou or not self.pronto():
            return
        if self.no_labirinto:
            self.exp.observa()
        if self.indice < 0:
            self.regiao = self.p.pose()[:2] if self.etapas[0] == 'linha_ida' else None
            self.proxima()
            return
        self.p.texto = f'missao {self.numero}: {self.etapas[self.indice]}'
        if self.acao is not None and self.acao.robot_state == 'done':
            acao, self.acao = self.acao, None
            self.ao_terminar(acao.resultado == 'ok')

    def pronto(self):
        falta = [nome for nome, ok in (
            ('odometria (/odom)', self.p.odom is not None),
            ('laser (/scan)', self.p.leituras is not None),
            ('imagem da camera', self.p.tem_imagem(5.0)),
            ('TF map -> base_footprint (Cartographer)', self.p.pose() is not None),
            ('mapa (/map do Cartographer)', self.p.mapa() is not None)) if not ok]
        if falta:
            self.get_logger().info('Esperando: ' + ', '.join(falta), throttle_duration_sec=3.0)
        return not falta

    def proxima(self):
        self.indice += 1
        self.tentativas = 0
        if self.indice >= len(self.etapas):
            self.conclui('MISSAO CONCLUIDA')
            return
        self.inicia_etapa()

    def inicia_etapa(self):
        nome = self.etapas[self.indice]
        self.get_logger().info(f'=== etapa {self.indice + 1}/{len(self.etapas)}: {nome}')
        getattr(self, 'etapa_' + nome)()

    def roda(self, acao, ao_terminar):
        self.acao, self.ao_terminar = acao, ao_terminar

    def padrao(self, ok):
        """Etapa deu certo: vai para a proxima. Falhou: repete ate 3 vezes."""
        if ok:
            self.proxima()
        else:
            self.tentativas += 1
            if self.tentativas >= MAX_TENTATIVAS:
                self.conclui('FALHA na etapa ' + self.etapas[self.indice])
            else:
                self.inicia_etapa()

    def conclui(self, texto):
        self.terminou = True
        self.cmd_vel_pub.publish(Twist())
        self.salva()
        self.get_logger().info(texto)

    # linha
    def etapa_linha_ida(self):
        self.linha.reset('ida')
        self.roda(self.linha, self.padrao)

    def etapa_linha_volta(self):
        self.no_labirinto = False
        self.p.paredes_virtuais = []
        if self.regiao is None:
            self.regiao = self.regiao_pela_saida()
        self.linha.reset('volta', self.regiao)
        self.roda(self.linha, self.fim_linha_volta)

    def fim_linha_volta(self, ok):
        """Se a linha acabou fora da regiao, termina de chegar nela pelo mapa."""
        if ok and self.regiao is not None and not self.linha.na_regiao():
            self.nav.reset(self.regiao, tol=TOL_REGIAO_M, desconhecido_ok=True)
            self.roda(self.nav, self.padrao)
        else:
            self.padrao(ok)

    def regiao_pela_saida(self):
        """Regiao inicial no mapa, a partir da saida. Usa a medida gravada por uma
        missao 4 ou 9 ou, se nao houver, a do yaml."""
        if self.exp.saida is not None:
            x, y, yaw = self.exp.saida
        else:                                # missao 3 volta: comeca na saida
            x, y, yaw = self.p.pose()
            yaw += self.p.orientacao_paredes()
        pt = self.conhecido.get('regiao_da_saida', self.cfg['regiao_da_saida'])
        return (x + pt[0] * math.cos(yaw) - pt[1] * math.sin(yaw),
                y + pt[0] * math.sin(yaw) + pt[1] * math.cos(yaw))

    # labirinto
    def etapa_entrada(self):
        """Alinha com as paredes e marca a entrada (origem dos pontos conhecidos)."""
        self.alinha.reset(self.p.orientacao_paredes())
        self.roda(self.alinha, self.fim_entrada)

    def fim_entrada(self, _ok):
        """Grava a entrada no centro do corredor e liga a observacao."""
        esq, dir_ = self.p.dist_paredes()
        x, y, yaw = self.p.pose()
        if esq + dir_ < CORREDOR_MAX_M:
            lado = (esq - dir_) / 2
            x, y = x - lado * math.sin(yaw), y + lado * math.cos(yaw)
        self.exp.define_entrada((x, y, yaw))
        self.no_labirinto = True
        self.proxima()

    def etapa_dentro(self):
        """Missao 8: comeca dentro do labirinto, ja carregando o creeper.
        Fecha e levanta a garra antes de andar, para o creeper nao cair."""
        self.no_labirinto = True
        self.p.carregando = True
        self.entrega.sequencia_garra(['fechar', 'cima'])
        self.espera_garra = self.create_timer(0.1, self.garra_pronta)

    def garra_pronta(self):
        if self.entrega.sequencia_pronta():
            self.espera_garra.cancel()
            self.proxima()

    def etapa_explorar_saida(self):
        if self.exp.saida is not None:
            self.vai_para_saida()
            return
        self.exp.reset(False, self.achou_saida, buscar_saida=True)
        self.roda(self.exp, self.fim_explorar_saida)

    def achou_saida(self):
        return self.exp.saida is not None

    def fim_explorar_saida(self, ok):
        if ok:
            self.vai_para_saida()
        else:
            self.padrao(False)

    def vai_para_saida(self):
        x, y, yaw = self.exp.saida
        self.get_logger().info('Indo para a saida.')
        self.nav.reset((x, y), yaw=yaw, tol=TOL_SAIDA_M)
        self.roda(self.nav, self.chegou_saida)

    def chegou_saida(self, ok):
        if ok:
            self.get_logger().info('SAIDA ALCANCADA')
        self.padrao(ok)

    def etapa_explorar_creeper(self):
        self.exp.reset(True, self.achou_creeper)
        self.roda(self.exp, self.fim_explorar_creeper)

    def achou_creeper(self):
        return self.exp.creeper is not None

    def fim_explorar_creeper(self, ok):
        if ok:
            self.aproxima()
        else:
            self.padrao(False)

    def etapa_explorar_tag(self):
        if self.exp.tag is not None:
            self.proxima()
            return
        self.exp.reset(True, self.achou_tag)
        self.roda(self.exp, self.padrao)

    def achou_tag(self):
        return self.exp.tag is not None

    def aproxima(self):
        """Navega ate uma celula livre perto do creeper, olhando para ele."""
        cx, cy, _ = self.exp.creeper
        self.p.obstaculos = [(cx, cy, RAIO_CREEPER_M)]
        mapa, pose = self.p.mapa(), self.p.pose()
        busca = mapa.busca(pose[0], pose[1])
        custos = None if busca is None else busca[0]
        melhor = None
        for passo in range(DIRECOES_CREEPER):
            for raio in DIST_CREEPER_M:
                angulo = passo * math.pi / (DIRECOES_CREEPER / 2)
                px, py = cx + raio * math.cos(angulo), cy + raio * math.sin(angulo)
                linha, coluna = mapa.celula(px, py)
                if custos is None or not mapa.dentro(linha, coluna) \
                        or not math.isfinite(custos[linha, coluna]):
                    continue
                frente = mapa.celula(cx + FOLGA_CREEPER_M * math.cos(angulo),
                                     cy + FOLGA_CREEPER_M * math.sin(angulo))
                if not mapa.visada(linha, coluna, *frente):
                    continue
                nota = custos[linha, coluna] * mapa.res - PESO_LONGE_PAREDE * mapa.dist[linha, coluna]
                if melhor is None or nota < melhor[0]:
                    melhor = (nota, px, py, normaliza(angulo + math.pi))
        if melhor is None:
            self.get_logger().warn('Creeper sem ponto de aproximacao; descartando.')
            self.exp.creeper, self.exp.obs_creeper, self.p.obstaculos = None, {}, []
            self.padrao(False)
            return
        self.nav.reset(melhor[1:3], yaw=melhor[3], tol=TOL_APROXIMA_M)
        self.roda(self.nav, self.padrao)

    def etapa_pegar(self):
        cor = self.exp.creeper[2] if self.exp.creeper else None
        self.pega.reset(cor)
        self.roda(self.pega, self.fim_pegar)

    def fim_pegar(self, ok):
        if ok:
            self.p.obstaculos = []
        self.padrao(ok)

    # labirinto conhecido: pontos no referencial da entrada; sem eles, explora
    def no_mapa(self, pt):
        x, y, yaw = self.exp.entrada
        return (x + pt[0] * math.cos(yaw) - pt[1] * math.sin(yaw),
                y + pt[0] * math.sin(yaw) + pt[1] * math.cos(yaw))

    def etapa_ir_creeper(self):
        if 'creeper' not in self.conhecido or self.tentativas > 0:
            self.etapa_explorar_creeper()
            return
        destino = self.no_mapa(self.conhecido['creeper'])
        self.nav.reset(destino, tol=TOL_VER_CREEPER_M, desconhecido_ok=True)
        self.vigia = self.create_timer(0.2, self.viu_creeper)
        self.roda(self.nav, self.fim_ir_creeper)

    def fim_ir_creeper(self, _ok):
        self.vigia.cancel()
        if self.achou_creeper():
            self.aproxima()
        else:
            self.etapa_explorar_creeper()

    def viu_creeper(self):
        if self.exp.creeper is not None and self.nav.robot_state != 'done':
            self.nav.cancela()

    def etapa_ir_saida(self):
        if self.exp.saida is not None or 'saida' not in self.conhecido or self.tentativas > 0:
            self.etapa_explorar_saida()
            return
        x, y, yaw = self.conhecido['saida']
        destino = self.no_mapa((x, y))
        yaw = normaliza(yaw + self.exp.entrada[2])
        self.saida_conhecida = (destino[0], destino[1], yaw)
        self.nav.reset(destino, yaw=yaw, tol=TOL_SAIDA_M, desconhecido_ok=True)
        self.roda(self.nav, self.fim_ir_saida)

    def fim_ir_saida(self, ok):
        if ok and self.exp.saida is None:
            self.exp.saida = self.saida_conhecida
        self.padrao(ok)

    # entrega
    def etapa_entregar(self):
        self.entrega.reset()
        self.roda(self.entrega, self.padrao)

    # ----------------------------------------------------------- resultados
    def na_entrada(self, pt):
        x, y, yaw = self.exp.entrada
        dx, dy = pt[0] - x, pt[1] - y
        return [round(dx * math.cos(yaw) + dy * math.sin(yaw), 3),
                round(-dx * math.sin(yaw) + dy * math.cos(yaw), 3)]

    def le_conhecido(self):
        arq = os.path.join(self.pasta, 'labirinto_conhecido.yaml')
        if os.path.exists(arq):
            with open(arq) as f:
                return yaml.safe_load(f) or {}
        return {}

    def salva(self):
        """Registra o que foi achado (frame map) e os pontos no frame da entrada."""
        dados = {'missao': str(self.numero)}
        if self.exp.tag:
            id_tag, x, y = self.exp.tag
            dados['apriltag'] = {'id': id_tag, 'mapa': [round(x, 3), round(y, 3)]}
        for nome in ('creeper', 'saida', 'entrada'):
            valor = getattr(self.exp, nome)
            if valor:
                dados[nome] = {'mapa': [valor[0], valor[1]]}
                if self.exp.entrada:
                    dados[nome]['na_entrada'] = self.na_entrada(valor)
        with open(os.path.join(self.pasta, f'missao_{self.numero}.yaml'), 'w') as f:
            yaml.safe_dump(dados, f)
        # a pista nao muda: guarda onde fica a regiao inicial em relacao a saida
        if self.numero in (4, 9) and self.regiao and self.exp.saida:
            x, y, yaw = self.exp.saida
            dx, dy = self.regiao[0] - x, self.regiao[1] - y
            conhecido = dict(self.conhecido)
            a_frente = dx * math.cos(yaw) + dy * math.sin(yaw)
            a_esquerda = -dx * math.sin(yaw) + dy * math.cos(yaw)
            conhecido['regiao_da_saida'] = [round(a_frente, 3), round(a_esquerda, 3)]
            self.grava_conhecido(conhecido)
        # so as missoes de exploracao geram o mapa que as missoes 1, 2 e 4 podem usar
        if self.exp.entrada and self.numero in (1, 2, 5, 6):
            conhecido = dict(self.conhecido)
            if self.exp.creeper:
                conhecido['creeper'] = self.na_entrada(self.exp.creeper)
            if self.exp.saida:
                conhecido['saida'] = self.na_entrada(self.exp.saida) + [
                    round(normaliza(self.exp.saida[2] - self.exp.entrada[2]), 3)]
            self.grava_conhecido(conhecido)

    def grava_conhecido(self, dados):
        self.conhecido = dados
        with open(os.path.join(self.pasta, 'labirinto_conhecido.yaml'), 'w') as f:
            yaml.safe_dump(dados, f)

    def publica_marcadores(self):
        arr = MarkerArray()
        itens = [('entrada', self.exp.entrada, (0, 0, 1)), ('saida', self.exp.saida, (1, 1, 0)),
                 ('creeper', self.exp.creeper, (0, 1, 0)),
                 ('tag', self.exp.tag and self.exp.tag[1:], (1, 0, 1))]
        for i, (nome, v, cor) in enumerate(itens):
            if not v:
                continue
            m = Marker()
            m.header.frame_id = 'map'
            m.ns, m.id, m.type = 'projeto', i, Marker.TEXT_VIEW_FACING
            m.pose.position.x, m.pose.position.y, m.pose.position.z = float(v[0]), float(v[1]), 0.2
            m.scale.z = 0.25
            m.color.r, m.color.g, m.color.b, m.color.a = *map(float, cor), 1.0
            m.text = nome if nome != 'tag' else f'tag {self.exp.tag[0]}'
            arr.markers.append(m)
        if len(self.nav.caminho) > 1 and self.nav.robot_state != 'done':
            m = Marker()
            m.header.frame_id = 'map'
            m.ns, m.id, m.type = 'projeto', 20, Marker.POINTS
            m.scale.x = m.scale.y = 0.04
            m.color.r = m.color.a = 1.0
            m.points = [Point(x=float(a), y=float(b)) for a, b in self.nav.caminho]
            arr.markers.append(m)
        self.marc_pub.publish(arr)


def main(args=None):
    cv2.setNumThreads(2)
    rclpy.init(args=args, signal_handler_options=rclpy.SignalHandlerOptions.NO)
    percepcao = Percepcao()
    missao = Missao(percepcao)
    ex = SingleThreadedExecutor()
    for no in [percepcao, missao, *missao.nos]:
        ex.add_node(no)
    try:
        while rclpy.ok() and not missao.terminou:
            ex.spin_once(timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        # garante o robo parado mesmo se vier um segundo Ctrl+C
        for _ in range(5):
            try:
                missao.cmd_vel_pub.publish(Twist())
                time.sleep(0.05)
            except KeyboardInterrupt:
                pass
        rclpy.shutdown()


if __name__ == '__main__':
    main()
