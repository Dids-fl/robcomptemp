#!/usr/bin/env python3
"""Calibracao das cores no robo real (o robo fica parado).

Uso (com o robo ligado e conectado):
    python3 robcomp_projeto/ferramentas/calibra_hsv.py     (na raiz do repositorio)

Abre duas janelas:
  - "camera": imagem do robo; clique num ponto para imprimir o HSV dele no terminal.
  - "mascaras": o que o real.yaml enxerga hoje como linha amarela (amarelo) e como
    creeper vermelho, verde e azul (em suas cores).
Teclas: 1 = so linha, 2 = so creepers, 0 = tudo, q = sair.

Se a linha ou o creeper nao aparecerem inteiros na mascara (ou aparecer chao/madeira),
ajuste hsv_min/hsv_max (linha) ou creeper.faixas no real.yaml e rode de novo.
"""
import os

import cv2
import numpy as np
import rclpy
import rclpy.executors
import yaml
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image

AQUI = os.path.dirname(os.path.abspath(__file__))
CONFIG = os.path.join(AQUI, '..', 'config', 'real.yaml')
CORES_BGR = {'red': (0, 0, 255), 'green': (0, 200, 0), 'blue': (255, 0, 0)}


class CalibraHSV(Node):
    def __init__(self):
        super().__init__('calibra_hsv')
        with open(CONFIG) as f:
            self.cfg = yaml.safe_load(f)
        self.bridge = CvBridge()
        self.hsv = None
        self.modo = 0
        self.n = 0
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        for topico in self.cfg['topicos_imagem']:
            self.create_subscription(CompressedImage, topico, self.imagem, qos)
        for topico in ('/image_raw', '/camera/image_raw'):     # imagem crua, se for a que chega
            self.create_subscription(Image, topico, self.imagem, qos)
        cv2.namedWindow('camera')
        cv2.setMouseCallback('camera', self.clique)
        self.get_logger().info('Clique na janela "camera" para ver o HSV. q para sair.')
        self.get_logger().info('Assinando: ' + ', '.join(self.cfg['topicos_imagem'] + ['/image_raw', '/camera/image_raw']))
        self.inicio = self.get_clock().now()
        self.create_timer(0.05, self.tick)   # mantem a janela viva mesmo sem imagem

    def tick(self):
        if self.n == 0:
            espera = (self.get_clock().now() - self.inicio).nanoseconds / 1e9
            tela = np.zeros((240, 640, 3), np.uint8)
            cv2.putText(tela, 'aguardando imagem do robo... %.0f s' % espera, (20, 120),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
            cv2.imshow('camera', tela)
            if espera > 5 and int(espera * 20) % 100 == 0:   # a cada 5 s
                topicos = [n for n, tipos in self.get_topic_names_and_types()
                           if any('Image' in tp for tp in tipos) and self.count_publishers(n) > 0]
                self.get_logger().warn(
                    'Nenhuma imagem ainda. Topicos de imagem com publicador: %s '
                    '(nenhum = o computador nao esta vendo o robo: confira o Wi-Fi do robo '
                    'e o ROS_DOMAIN_ID)' % (topicos or 'nenhum'))
        tecla = cv2.waitKey(1) & 0xFF
        if tecla in (ord('0'), ord('1'), ord('2')):
            self.modo = int(chr(tecla))
        elif tecla == ord('q'):
            raise SystemExit

    def clique(self, evento, x, y, *_):
        if evento == cv2.EVENT_LBUTTONDOWN and self.hsv is not None:
            h, s, v = self.hsv[y, x]
            print(f'HSV em ({x}, {y}): [{h}, {s}, {v}]')

    def imagem(self, msg):
        if isinstance(msg, CompressedImage):
            frame = self.bridge.compressed_imgmsg_to_cv2(msg, 'bgr8')
        else:
            frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        self.n += 1
        if self.n == 1:
            self.get_logger().info(f'Recebendo imagem {frame.shape[1]}x{frame.shape[0]}.')
        self.hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        saida = np.zeros_like(frame)
        if self.modo in (0, 1):
            lin = self.cfg['linha']
            mascara = cv2.inRange(self.hsv, np.array(lin['hsv_min']), np.array(lin['hsv_max']))
            topo = int(lin['roi_inicio'] * frame.shape[0])
            mascara[:topo] = 0                    # o segue-linha so olha daqui para baixo
            saida[mascara > 0] = (0, 255, 255)
            cv2.line(frame, (0, topo), (frame.shape[1], topo), (0, 255, 255), 1)
        if self.modo in (0, 2):
            for cor in self.cfg['creeper']['cores']:
                total = np.zeros(frame.shape[:2], np.uint8)
                for faixa_min, faixa_max in self.cfg['creeper']['faixas'][cor]:
                    total |= cv2.inRange(self.hsv, np.array(faixa_min), np.array(faixa_max))
                saida[total > 0] = CORES_BGR[cor]
        cv2.imshow('camera', frame)
        cv2.imshow('mascaras', saida)


def main():
    rclpy.init()
    no = CalibraHSV()
    try:
        rclpy.spin(no)
    except (SystemExit, KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    cv2.destroyAllWindows()
    no.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
