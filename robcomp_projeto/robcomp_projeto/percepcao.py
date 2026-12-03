"""No que concentra os sensores. As acoes leem daqui em vez de cada uma
assinar laser, camera, mapa e TF por conta propria."""
import math
import os
import time

import cv2
import numpy as np
import yaml
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from robcomp_interfaces.msg import TaginfoArray
from sensor_msgs.msg import CameraInfo, CompressedImage, Image, LaserScan
from tf2_ros import Buffer, TransformListener

from robcomp_projeto import visao
from robcomp_projeto.planejador import Mapa, normaliza


def yaw_de(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Percepcao(Node):
    def __init__(self):
        super().__init__('percepcao')
        self.declare_parameter('ambiente', 'sim')
        self.declare_parameter('mostrar', False)
        ambiente = self.get_parameter('ambiente').value
        arquivo = os.path.join(get_package_share_directory('robcomp_projeto'), 'config', ambiente + '.yaml')
        with open(arquivo) as f:
            self.cfg = yaml.safe_load(f)
        self.mostrar = self.get_parameter('mostrar').value

        self.bridge = CvBridge()
        self.odom = None
        self.angulos = None      # rad, 0 = frente, positivo = esquerda
        self.leituras = None     # m, inf quando invalida
        self.t_scan = self.t_odom = -1e9   # relogio de parede (monotonic)
        self.info = None         # (largura, fx) do camera_info, se publicado
        self.tracos = []
        self.creepers = []
        self.t_img = 0.0
        self.t_quadro = 0.0
        self.img_w, self.img_h = 640, 480
        self.tags = []           # [{id, ang, dist, x_px}]
        self.tags_novas = []     # [(tag, pose, creepers)] ainda nao processadas
        self.msg_mapa = None
        self.versao_mapa = 0
        self.paredes_virtuais = []
        self.obstaculos = []     # [(x, y, raio)] creeper ja localizado
        self.carregando = False
        self.texto = ''
        self._cache = (None, None)

        qos_best_effort = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Odometry, '/odom', self.odom_callback, qos_best_effort)
        self.create_subscription(LaserScan, '/scan', self.laser_callback, qos_best_effort)
        # Imagem comprimida: a crua (~900 KB) se perde na rede. O nome do topico muda
        # entre o robo real e o simulador, por isso assina os dois (APS 7).
        for topico in self.cfg['topicos_imagem']:
            tipo = CompressedImage if topico.endswith('compressed') else Image
            self.create_subscription(tipo, topico, self.image_callback, qos_best_effort)
        for topico in self.cfg['topicos_info']:
            self.create_subscription(CameraInfo, topico, self.info_callback, qos_best_effort)
        self.create_subscription(TaginfoArray, '/tag_list', self.tag_callback,
                                 QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(
            OccupancyGrid, '/map', self.mapa_callback,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.VOLATILE))
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)

    def agora(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # -------------------------------------------------------------- sensores
    def odom_callback(self, msg):
        o = msg.pose.pose
        self.t_odom = time.monotonic()
        self.odom = (o.position.x, o.position.y, yaw_de(o.orientation))

    def laser_callback(self, msg):
        leituras = np.array(msg.ranges, dtype=float)
        invalida = ~np.isfinite(leituras)
        invalida |= (leituras < max(0.05, msg.range_min)) | (leituras > msg.range_max)
        leituras[invalida] = np.inf
        angulos = msg.angle_min + np.arange(len(leituras)) * msg.angle_increment
        self.angulos = np.arctan2(np.sin(angulos), np.cos(angulos))
        self.leituras = leituras
        self.t_scan = time.monotonic()

    def sensores_ok(self, prazo=1.0):
        """Laser e odometria recentes (APS 8): se a rede cair, o robo para."""
        t = time.monotonic()
        return t - self.t_scan < prazo and t - self.t_odom < prazo

    def setor(self, centro_graus, meia_abertura):
        """Leituras do laser num setor (graus; 0 = frente, 90 = esquerda)."""
        if self.leituras is None:
            return np.array([np.inf])
        delta = self.angulos - math.radians(centro_graus)
        diferenca = np.abs(np.arctan2(np.sin(delta), np.cos(delta)))
        fatia = self.leituras[diferenca <= math.radians(meia_abertura)]
        return fatia if fatia.size else np.array([np.inf])

    def dist(self, centro_graus, meia_abertura):
        return float(np.min(self.setor(centro_graus, meia_abertura)))

    def dist_paredes(self):
        """Distancia mediana das paredes a esquerda e a direita."""
        return (float(np.median(self.setor(90, 20))), float(np.median(self.setor(-90, 20))))

    def image_callback(self, msg):
        # 15 quadros por segundo bastam; sobra CPU para o planejamento
        if time.monotonic() - self.t_quadro < 0.06:
            return
        self.t_quadro = time.monotonic()
        if isinstance(msg, CompressedImage):
            frame = self.bridge.compressed_imgmsg_to_cv2(msg, 'bgr8')
        else:
            frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        self.img_h, self.img_w = frame.shape[:2]
        fx = self.fx()
        self.tracos = visao.tracos_da_linha(frame, self.cfg['linha'])
        self.creepers = visao.acha_creepers(frame, self.cfg['creeper'], fx)
        for c in self.creepers:
            c['erro'] = (self.img_w / 2 - c['cx']) / (self.img_w / 2)
            c['ang'] = math.atan2(self.img_w / 2 - c['cx'], fx)
        self.t_img = self.agora()
        if self.mostrar:
            self.desenha(frame)

    def fx(self):
        """Distancia focal em pixels: do camera_info (calibracao) ou, sem ele, do
        campo de visao horizontal do yaml."""
        if self.info is not None:
            return self.info[1] * self.img_w / self.info[0]
        return self.img_w / 2 / math.tan(math.radians(self.cfg['camera']['fov_graus']) / 2)

    def info_callback(self, msg):
        if msg.width > 0 and msg.k[0] > 0:
            self.info = (msg.width, msg.k[0])

    def tem_imagem(self, idade=0.7):
        return self.t_img > 0 and self.agora() - self.t_img < idade

    def desenha(self, frame):
        for cx, cy in self.tracos:
            cv2.circle(frame, (int(cx), int(cy)), 7, (0, 0, 255), -1)
        for c in self.creepers:
            x, y, w, h = c['caixa']
            cv2.rectangle(frame, (x, y), (x + w, y + h), (255, 255, 0), 2)
            cv2.putText(frame, f"{c['cor']} {c['dist']:.2f}m", (x, max(15, y - 5)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 1)
        for t in self.tags:
            cv2.putText(frame, f"tag {t['id']} {t['dist']:.2f}m", (int(t['x_px']), 40),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
        cv2.putText(frame, self.texto, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
        cv2.imshow('Projeto', frame)
        cv2.waitKey(1)

    def tag_callback(self, msg):
        camera = self.cfg['camera']
        # o detector pode usar a imagem em outra resolucao
        escala = self.img_w / (self.info[0] if self.info else camera['largura_tag'])
        self.tags = [{'id': int(tag.id), 'x_px': tag.center.x * escala,
                      'ang': math.atan2(self.img_w / 2 - tag.center.x * escala, self.fx()),
                      'dist': float(tag.distance) * camera['fator_dist_tag']} for tag in msg.tags]
        if self.tags:
            pose = self.pose()
            if pose is not None:
                # guarda os creepers deste instante: com o robo girando, a proxima
                # imagem ja mostra o creeper em outro lugar
                creepers = list(self.creepers)
                self.tags_novas += [(tag, pose, creepers) for tag in self.tags]
                self.tags_novas = self.tags_novas[-50:]

    # --------------------------------------------------------- pose e mapa
    def mapa_callback(self, msg):
        self.msg_mapa = msg
        self.versao_mapa += 1

    def pose(self):
        """(x, y, yaw) do robo no frame map, pela TF map -> base_footprint."""
        try:
            t = self.tf.lookup_transform('map', 'base_footprint', Time()).transform
        except Exception:
            return None
        return t.translation.x, t.translation.y, yaw_de(t.rotation)

    def mapa(self):
        """Mapa pronto para planejar (refeito so quando algo muda)."""
        if self.msg_mapa is None:
            return None
        chave = (self.versao_mapa, tuple(self.paredes_virtuais), tuple(self.obstaculos))
        if self._cache[0] != chave:
            msg, info = self.msg_mapa, self.msg_mapa.info
            self._cache = (chave, Mapa(msg.data, info.width, info.height, info.resolution,
                                       info.origin.position.x, info.origin.position.y,
                                       self.cfg['nav'], self.paredes_virtuais, self.obstaculos))
        return self._cache[1]

    def projeta(self, ang, dist, pose=None):
        """Ponto do mapa a `dist` metros na direcao `ang` do robo."""
        pose = pose or self.pose()
        if pose is None:
            return None
        x, y, yaw = pose
        return x + dist * math.cos(yaw + ang), y + dist * math.sin(yaw + ang)

    # ------------------------------------------------- geometria do labirinto
    def orientacao_paredes(self):
        """Angulo (rad, em +-45 graus) que falta girar para ficar alinhado as paredes.

        Usa a direcao entre pontos vizinhos do laser; como as paredes sao
        perpendiculares, multiplica o angulo por 4 antes de tirar a media."""
        ok = np.isfinite(self.leituras) & (self.leituras < 1.5)
        r = np.where(ok, self.leituras, 0.0)
        x, y = r * np.cos(self.angulos), r * np.sin(self.angulos)
        soma = 0j
        salto = 5
        for i in range(0, len(ok)):
            j = (i + salto) % len(ok)
            if ok[i] and ok[j]:
                dx, dy = x[j] - x[i], y[j] - y[i]
                d = math.hypot(dx, dy)
                if 0.01 < d < 0.20:
                    soma += d * np.exp(4j * math.atan2(dy, dx))
        return 0.0 if abs(soma) < 1e-6 else float(np.angle(soma)) / 4.0

    def porta_a_frente(self, alcance=1.0):
        """Meio (x, y) de uma porta a frente, no referencial do robo, ou None.

        Porta: um batente de cada lado, vao de 0,35 a 0,95 m livre ate um pouco
        depois dele, e parede (nao so um poste) encostada em um dos batentes."""
        ok = np.isfinite(self.leituras) & (self.leituras < 1.6)
        x = self.leituras[ok] * np.cos(self.angulos[ok])
        y = self.leituras[ok] * np.sin(self.angulos[ok])
        perto = (x > 0.05) & (x < alcance)
        lados = []
        for sinal in (1, -1):
            lado = perto & (sinal * y > 0.15) & (sinal * y < 0.70)
            if lado.sum() < 2:
                return None
            borda = (sinal * y[lado]).min()
            na_borda = lado & (sinal * y < borda + 0.06)
            lados.append((float(x[na_borda].min()), borda))
        xp = (lados[0][0] + lados[1][0]) / 2
        if not 0.35 < lados[0][1] + lados[1][1] < 0.95 or abs(lados[0][0] - lados[1][0]) > 0.35:
            return None
        if ((x > 0.0) & (x < xp + 0.25) & (np.abs(y) <= 0.13)).any():
            return None
        fachada = (np.abs(x - xp) < 0.15) & (np.abs(y) < 1.3)
        if not any(np.ptp(y[fachada & (s * y > 0.15)]) > 0.25
                   for s in (1, -1) if (fachada & (s * y > 0.15)).sum() > 2):
            return None
        return xp, (lados[0][1] - lados[1][1]) / 2

    def setor_livre(self, dist_min, falha_graus=12):
        """Maior setor contiguo com leituras acima de dist_min.
        Ignora falhas estreitas (poste, perna de mesa). -> (largura, centro) em rad."""
        ordem = np.argsort(self.angulos)
        ang = self.angulos[ordem]
        livre = self.leituras[ordem] > dist_min
        n = len(livre)
        passo = 2 * math.pi / n
        max_falha = int(math.radians(falha_graus) / passo)
        # preenche falhas curtas, tratando o circulo como lista dobrada
        dupla = np.concatenate([livre, livre])
        pos = 0
        while pos < 2 * n:
            if not dupla[pos]:
                fim_falha = pos
                while fim_falha < 2 * n and not dupla[fim_falha]:
                    fim_falha += 1
                if fim_falha - pos <= max_falha and pos > 0 and fim_falha < 2 * n:
                    dupla[pos:fim_falha] = True
                pos = fim_falha
            else:
                pos += 1
        melhor, inicio_melhor, inicio = 0, 0, None
        for pos in range(2 * n + 1):
            if pos < 2 * n and dupla[pos]:
                if inicio is None:
                    inicio = pos
            elif inicio is not None:
                if pos - inicio > melhor:
                    melhor, inicio_melhor = pos - inicio, inicio
                inicio = None
        melhor = min(melhor, n)
        centro = ang[0] + (inicio_melhor + melhor / 2) * passo
        return melhor * passo, normaliza(centro)
