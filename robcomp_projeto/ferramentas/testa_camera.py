#!/usr/bin/env python3
"""Abre uma janela para cada topico de imagem publicado (cru e comprimido).
Mostra no titulo o topico, o tipo e quantos quadros por segundo chegam. q sai."""
import time

import cv2
import numpy as np
import rclpy
import rclpy.executors
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image

TIPOS = {'sensor_msgs/msg/Image': Image, 'sensor_msgs/msg/CompressedImage': CompressedImage}


class TestaCamera(Node):
    def __init__(self):
        super().__init__('testa_camera')
        self.bridge = CvBridge()
        self.assinados = {}      # topico -> [quadros, ultimo instante, imagem]
        self.qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_timer(1.0, self.procura)
        self.create_timer(0.05, self.mostra)
        print('Procurando topicos de imagem... (q numa janela para sair)')

    def procura(self):
        for topico, tipos in self.get_topic_names_and_types():
            for tipo in tipos:
                if tipo in TIPOS and topico not in self.assinados and self.count_publishers(topico) > 0:
                    self.assinados[topico] = [0, time.time(), None, tipo.split('/')[-1]]
                    self.create_subscription(TIPOS[tipo], topico,
                                             lambda msg, t=topico: self.recebe(t, msg), self.qos)
                    print(f'Assinando {topico} ({tipo})')

    def recebe(self, topico, msg):
        try:
            if isinstance(msg, CompressedImage):
                img = self.bridge.compressed_imgmsg_to_cv2(msg, 'bgr8')
            else:
                img = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception as erro:   # formato que o cv_bridge nao converte
            print(f'{topico}: nao consegui converter ({erro})')
            return
        dados = self.assinados[topico]
        dados[0] += 1
        dados[2] = img
        if dados[0] == 1:
            print(f'{topico}: PRIMEIRA IMAGEM {img.shape[1]}x{img.shape[0]}')

    def mostra(self):
        agora = time.time()
        for topico, dados in self.assinados.items():
            n, t0, img, tipo = dados
            fps = n / max(agora - t0, 1e-3)
            if img is None:
                img = np.zeros((120, 480, 3), np.uint8)
                cv2.putText(img, 'sem imagem ainda', (20, 70), cv2.FONT_HERSHEY_SIMPLEX, 0.8,
                            (255, 255, 255), 2)
            tela = img.copy()
            cv2.putText(tela, f'{tipo} {fps:.1f} fps', (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                        (0, 255, 0), 2)
            cv2.imshow(topico, tela)
        if (cv2.waitKey(1) & 0xFF) == ord('q'):
            raise SystemExit


def main():
    rclpy.init()
    no = TestaCamera()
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
