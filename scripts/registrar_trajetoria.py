#!/usr/bin/env python3
"""
registrar_trajetoria.py – Grava a trajetória "verdade de campo" do TIGO no Gazebo.

Independe do controlador: serve tanto para o yolo_depth_gap.py quanto para o
gap_phase35.py (baseline), o que permite comparar os dois com a mesma métrica.

Assina:
  /world/<GZ_WORLD_NAME>/pose/info  (tf2_msgs/TFMessage) – pose real do robô no simulador
  /cmd_vel                          (geometry_msgs/Twist) – último comando enviado

Escreve <saida>/trajetoria.csv com: t_epoch, t_rel, x, y, yaw, vx_cmd, wz_cmd
(no máximo 20 linhas por segundo).

Uso:
  python3 scripts/registrar_trajetoria.py --saida resultados/exec01_yolo --duracao 90
"""
import argparse
import csv
import math
import os
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from tf2_msgs.msg import TFMessage


class RegistradorTrajetoria(Node):
    def __init__(self, saida, duracao, nome_robo='tigo'):
        super().__init__('registrar_trajetoria')
        world = os.environ.get('GZ_WORLD_NAME') or 'lacea_world'
        os.makedirs(saida, exist_ok=True)
        self.arquivo = open(os.path.join(saida, 'trajetoria.csv'), 'w', newline='')
        self.w = csv.writer(self.arquivo)
        self.w.writerow(['t_epoch', 't_rel', 'x', 'y', 'yaw', 'vx_cmd', 'wz_cmd'])
        self.nome_robo = nome_robo
        self.duracao = duracao
        self.t0 = None
        self.ultima_linha = 0.0
        self.vx = 0.0
        self.wz = 0.0
        self.n = 0
        self.terminou = False
        self.create_subscription(TFMessage, f'/world/{world}/pose/info', self.pose_cb, 10)
        self.create_subscription(Twist, '/cmd_vel', self.cmd_cb, 10)
        self.get_logger().info(f"Gravando trajetória de '{nome_robo}' em {saida}/trajetoria.csv "
                               f"(mundo={world}, duração={'ilimitada' if duracao <= 0 else f'{duracao:.0f}s'})")

    def cmd_cb(self, msg):
        self.vx = msg.linear.x
        self.wz = msg.angular.z

    def pose_cb(self, msg):
        tf = next((t for t in msg.transforms if t.child_frame_id == self.nome_robo), None)
        if tf is None:
            return
        agora = time.time()
        if self.t0 is None:
            self.t0 = agora
        if agora - self.ultima_linha < 0.05:
            return
        self.ultima_linha = agora
        q = tf.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        p = tf.transform.translation
        self.w.writerow([f"{agora:.3f}", f"{agora - self.t0:.3f}", f"{p.x:.4f}", f"{p.y:.4f}",
                         f"{yaw:.4f}", f"{self.vx:.3f}", f"{self.wz:.3f}"])
        self.n += 1
        if self.n % 40 == 0:
            self.arquivo.flush()
        if self.duracao > 0 and agora - self.t0 >= self.duracao:
            self.terminou = True

    def fechar(self):
        self.arquivo.close()
        self.get_logger().info(f"Trajetória salva ({self.n} amostras).")


def main():
    parser = argparse.ArgumentParser(description='Grava a trajetória real do TIGO no Gazebo')
    parser.add_argument('--saida', required=True, help='Pasta da execução (ex.: resultados/exec01_yolo)')
    parser.add_argument('--duracao', type=float, default=0.0, help='Segundos até encerrar (0 = até Ctrl+C)')
    parser.add_argument('--robo', default='tigo', help='Nome do modelo do robô no mundo')
    args, ros_args = parser.parse_known_args(sys.argv[1:])

    rclpy.init(args=ros_args)
    node = RegistradorTrajetoria(args.saida, args.duracao, args.robo)
    try:
        while rclpy.ok() and not node.terminou:
            rclpy.spin_once(node, timeout_sec=0.2)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.fechar()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
