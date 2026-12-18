#!/usr/bin/env python3
"""
yolo_depth_gap.py – Navegação autônoma reativa com fusão YOLO + Profundidade + GAP Following.

Combina a base comprovada de navegação por Gap (gap_phase35.py) com a camada de
percepção semântica do YOLO:
  1. Base reativa: detecção de gaps por perfil de profundidade horizontal (robusto e testado).
  2. Percepção Semântica: YOLO identifica classes de obstáculos na câmera RGB.
  3. Fusão Semântico-Espacial: para cada objeto detectado, a distância métrica Z é extraída
     da matriz de profundidade e uma margem de segurança proporcional à classe é inflacionada
     no perfil de navegação, forçando o GAP a contornar o objeto semântico com folga segura.
  4. Resiliência: se o YOLO ou a câmera RGB não estiverem disponíveis, o nó navega perfeitamente
     com Gap Following métrico puro, sem travar nem parar o robô.

Revisão v3 (2026-12-09) – ver docs/YOLO_DEPTH_GAP.md, seção 7:
  - FOV horizontal lido do camera_info (antes: 87 graus fixos; a câmera simulada tem 60 graus).
  - Margens por classe com os nomes reais do COCO ('dining table', não 'table'; 'box' não existe).
  - Só classes plausíveis em ambiente interno alteram a navegação (filtra falsos positivos como
    'stop sign' / 'traffic light'); todas as detecções continuam sendo registradas.
  - Publica /yolo/annotated (sensor_msgs/Image) para ver o que o robô "vê" dentro do Gazebo.
  - Registra deteccoes.csv, controle.csv, frames anotados e resumo.json em --log-dir.

Opção --varredura 180: quando o robô fica sem saída, em vez de girar 360 graus:
  1. usa um gap visto recentemente durante a navegação (memória de gaps), se houver um
     válido a até 90 graus para cada lado;
  2. senão, gira 90 graus para a direita e 90 graus para a esquerda procurando gaps
     (estado VARRENDO_LADOS);
  3. só se não achar nada faz a varredura de 360 graus.

Perfil de obstáculos por altura do chão (padrão, --perfil altura), como no gap_phase35.py do
robô físico: cada pixel de profundidade vira um ponto 3D e é obstáculo se estiver entre
--obst-h-min e --obst-h-max acima do chão, em qualquer linha da imagem. Assim obstáculos baixos
(pé de pessoa, pé de cadeira) entram no perfil. --perfil faixa usa o método anterior (só a faixa
horizontal do meio da imagem), para reproduzir as execuções antigas.

Tópicos ROS 2:
  - Profundidade: /ascamera_hp60c/camera_publisher/depth0/image_raw (sensor_msgs/Image)
  - RGB:          /ascamera_hp60c/camera_publisher/rgb0/image_raw (sensor_msgs/Image)
  - Pose:         /world/{GZ_WORLD_NAME}/pose/info (tf2_msgs/TFMessage)
  - Comandos:     /cmd_vel (geometry_msgs/Twist)
  - Camera info:  /ascamera_hp60c/camera_publisher/depth0/camera_info (sensor_msgs/CameraInfo)
  - Saída visual: /yolo/annotated (sensor_msgs/Image, bgr8)
"""

import argparse
import array
import csv
import json
import math
import os
import sys
import threading
import time
from datetime import datetime

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from geometry_msgs.msg import Twist
from tf2_msgs.msg import TFMessage

# Verificação segura de dependência YOLO
try:
    from ultralytics import YOLO
    ULTRALYTICS_DISPONIVEL = True
except ImportError:
    ULTRALYTICS_DISPONIVEL = False


# ============================================================================
# Detector YOLO Modular
# ============================================================================
class DetectorYOLO:
    # Margens de segurança adicionais (m) usando os NOMES REAIS das classes do COCO
    # (o YOLOv8 pré-treinado só conhece estas 80 classes). Só as classes deste dicionário
    # alteram a navegação; as demais são registradas mas ignoradas pelo controlador.
    MARGENS_CLASSE = {
        'person':        0.40,   # prioridade máxima: pedestres
        'dog':           0.35,
        'cat':           0.30,
        'chair':         0.25,
        'couch':         0.35,
        'bench':         0.30,
        'dining table':  0.30,
        'bed':           0.30,
        'potted plant':  0.20,
        'suitcase':      0.20,
        'backpack':      0.15,
        'bottle':        0.15,
        'tv':            0.20,
        'refrigerator':  0.25,
        'toilet':        0.20,
        'bicycle':       0.35,
    }
    MARGEM_PADRAO = 0.20         # usada só com --todas-classes

    def __init__(self, model_name='yolov8n.pt', conf_thresh=0.35, imgsz=320,
                 todas_classes=False, logger=None):
        self.logger = logger
        self.conf_thresh = conf_thresh
        self.imgsz = imgsz
        self.todas_classes = todas_classes
        self.modelo = None
        self.ativo = False

        if ULTRALYTICS_DISPONIVEL:
            try:
                if self.logger:
                    self.logger.info(f"[YOLO] Carregando modelo: {model_name}...")
                self.modelo = YOLO(model_name)
                self.ativo = True
                if self.logger:
                    self.logger.info(f"[YOLO] Modelo carregado (imgsz={imgsz}, conf>={conf_thresh}).")
            except Exception as e:
                if self.logger:
                    self.logger.warn(f"[YOLO] Não foi possível carregar '{model_name}': {e}. "
                                     "Operando em modo Gap Following puro.")
        else:
            if self.logger:
                self.logger.warn("[YOLO] 'ultralytics' não encontrado. Para habilitar YOLO: "
                                 "'pip install ultralytics'. Continuando com Gap Following métrico puro.")

    def classe_relevante(self, classe):
        return self.todas_classes or classe in self.MARGENS_CLASSE

    def obter_margem(self, classe):
        return self.MARGENS_CLASSE.get(classe, self.MARGEM_PADRAO)

    def detectar(self, frame_bgr):
        """Retorna (lista_de_deteccoes, latencia_ms)."""
        if not self.ativo or self.modelo is None or frame_bgr is None:
            return [], 0.0

        try:
            t0 = time.perf_counter()
            resultados = self.modelo(frame_bgr, verbose=False, conf=self.conf_thresh, imgsz=self.imgsz)
            latencia_ms = (time.perf_counter() - t0) * 1000.0
            deteccoes = []
            for r in resultados:
                for box in r.boxes:
                    x1, y1, x2, y2 = box.xyxy[0].cpu().numpy().astype(int)
                    conf = float(box.conf[0].cpu().numpy())
                    cls_id = int(box.cls[0].cpu().numpy())
                    cls_name = r.names.get(cls_id, f"obj_{cls_id}")
                    deteccoes.append({
                        'box': (int(x1), int(y1), int(x2), int(y2)),
                        'class': cls_name,
                        'conf': conf,
                        'margin_m': self.obter_margem(cls_name),
                        'relevante': self.classe_relevante(cls_name),
                    })
            return deteccoes, latencia_ms
        except Exception:
            return [], 0.0


# ============================================================================
# Registro de Resultados (CSV + frames anotados + resumo)
# ============================================================================
class RegistradorResultados:
    """Grava os dados de cada execução para análise posterior (scripts/avaliar_resultados.py).

    Arquivos em <log_dir>/:
      deteccoes.csv  – uma linha por objeto detectado (por frame de profundidade processado)
      controle.csv   – uma linha por ciclo de controle (estado, distâncias, comandos, latência)
      frames/        – imagens anotadas (no máximo 1 por segundo, só quando há detecções)
      metadados.json – configuração usada na execução
      resumo.json    – estatísticas agregadas, escrito ao encerrar o nó
    """

    def __init__(self, log_dir, metadados):
        self.dir = log_dir
        os.makedirs(os.path.join(log_dir, 'frames'), exist_ok=True)
        self.t0 = time.time()
        self.ultimo_frame_salvo = 0.0
        self.n_frames_salvos = 0
        self.classes_ja_vistas = set()
        self.contagem_classes = {}
        self.soma_conf_classes = {}
        self.latencias_ms = []
        self.n_ciclos = 0
        self.lock = threading.Lock()

        with open(os.path.join(log_dir, 'metadados.json'), 'w') as f:
            json.dump(metadados, f, indent=2, ensure_ascii=False)

        self.f_det = open(os.path.join(log_dir, 'deteccoes.csv'), 'w', newline='')
        self.w_det = csv.writer(self.f_det)
        self.w_det.writerow(['t_epoch', 't_rel', 'classe', 'conf', 'dist_z_m', 'angulo_graus',
                             'x1', 'y1', 'x2', 'y2', 'usada_na_navegacao', 'margem_m'])

        self.f_ctl = open(os.path.join(log_dir, 'controle.csv'), 'w', newline='')
        self.w_ctl = csv.writer(self.f_ctl)
        self.w_ctl.writerow(['t_epoch', 't_rel', 'estado', 'dist_frontal_m', 'vx', 'wz',
                             'n_deteccoes', 'n_usadas', 'n_criticos', 'latencia_yolo_ms', 'fov_graus'])

    def registrar_latencia(self, latencia_ms):
        if latencia_ms > 0.0:
            with self.lock:
                self.latencias_ms.append(latencia_ms)

    def registrar_ciclo(self, estado, dist_frontal, vx, wz, objetos, n_criticos, latencia_ms, fov_rad):
        agora = time.time()
        t_rel = agora - self.t0
        for o in objetos:
            x1, y1, x2, y2 = o['box']
            self.w_det.writerow([f"{agora:.3f}", f"{t_rel:.3f}", o['class'], f"{o['conf']:.3f}",
                                 f"{o['dist_z']:.3f}", f"{math.degrees(o['angulo']):.2f}",
                                 x1, y1, x2, y2, int(o['relevante']), f"{o['margin_m']:.2f}"])
            self.contagem_classes[o['class']] = self.contagem_classes.get(o['class'], 0) + 1
            self.soma_conf_classes[o['class']] = self.soma_conf_classes.get(o['class'], 0.0) + o['conf']
        self.w_ctl.writerow([f"{agora:.3f}", f"{t_rel:.3f}", estado,
                             '' if dist_frontal is None else f"{dist_frontal:.3f}",
                             f"{vx:.3f}", f"{wz:.3f}", len(objetos),
                             sum(1 for o in objetos if o['relevante']), n_criticos,
                             f"{latencia_ms:.1f}", f"{math.degrees(fov_rad):.2f}"])
        self.n_ciclos += 1
        if self.n_ciclos % 50 == 0:
            self.f_det.flush()
            self.f_ctl.flush()

    def talvez_salvar_frame(self, imagem, objetos):
        """Salva um frame anotado se houver detecções (máx. 1/s) ou se apareceu uma classe nova."""
        if imagem is None or not objetos:
            return
        agora = time.time()
        classes = {o['class'] for o in objetos}
        classe_nova = bool(classes - self.classes_ja_vistas)
        if not classe_nova and agora - self.ultimo_frame_salvo < 1.0:
            return
        self.classes_ja_vistas |= classes
        nome = f"{agora - self.t0:07.2f}s_" + '-'.join(sorted(c.replace(' ', '_') for c in classes)) + '.jpg'
        cv2.imwrite(os.path.join(self.dir, 'frames', nome), imagem)
        self.ultimo_frame_salvo = agora
        self.n_frames_salvos += 1

    def fechar(self, extra=None):
        with self.lock:
            lat = np.array(self.latencias_ms) if self.latencias_ms else np.array([0.0])
        resumo = {
            'duracao_s': round(time.time() - self.t0, 2),
            'ciclos_controle': self.n_ciclos,
            'frames_salvos': self.n_frames_salvos,
            'inferencias_yolo': len(self.latencias_ms),
            'latencia_yolo_ms': {
                'media': round(float(lat.mean()), 2),
                'p50': round(float(np.percentile(lat, 50)), 2),
                'p95': round(float(np.percentile(lat, 95)), 2),
                'max': round(float(lat.max()), 2),
            },
            'deteccoes_por_classe': {
                c: {'n': n, 'conf_media': round(self.soma_conf_classes[c] / n, 3)}
                for c, n in sorted(self.contagem_classes.items(), key=lambda kv: -kv[1])
            },
        }
        if extra:
            resumo.update(extra)
        with open(os.path.join(self.dir, 'resumo.json'), 'w') as f:
            json.dump(resumo, f, indent=2, ensure_ascii=False)
        self.f_det.close()
        self.f_ctl.close()
        return resumo


# ============================================================================
# Nó Principal: YoloDepthGap
# ============================================================================
class YoloDepthGap(Node):
    def __init__(self, model_name='yolov8n.pt', conf_thresh=0.35, show_gui=False,
                 imgsz=320, fov_graus=60.0, todas_classes=False, log_dir=None, hz_anotada=10.0,
                 varredura=360, memoria_s=5.0, memoria_m=0.5,
                 perfil='altura', cam_altura=0.16, obst_h_min=0.04, obst_h_max=0.50):
        super().__init__('yolo_depth_gap')

        self.depth_topic = '/ascamera_hp60c/camera_publisher/depth0/image_raw'
        self.rgb_topic   = '/ascamera_hp60c/camera_publisher/rgb0/image_raw'
        self.cmd_topic   = '/cmd_vel'
        # camera_info da câmera RGB (mesma pose e mesmo FOV da de profundidade no SDF).
        # O camera_info da câmera de PROFUNDIDADE no Gazebo Fortress vem com intrínsecos
        # inconsistentes (fx=277, cx=160 para uma imagem de 640 px), então não é usado.
        self.info_topic  = '/ascamera_hp60c/camera_publisher/rgb0/camera_info'
        self.anotada_topic = '/yolo/annotated'
        world_name       = os.environ.get('GZ_WORLD_NAME') or 'lacea_world'
        self.world_name  = world_name
        self.show_gui = show_gui
        if self.show_gui and os.environ.get('DISPLAY') is None:
            self.get_logger().warn("[GUI] A variável DISPLAY não está definida. Janela gráfica desabilitada.")
            self.show_gui = False
        elif self.show_gui:
            self.get_logger().info("[GUI] Janela gráfica ativada! Pressione a janela do OpenCV para visualizar.")

        self.detector = DetectorYOLO(model_name=model_name, conf_thresh=conf_thresh, imgsz=imgsz,
                                     todas_classes=todas_classes, logger=self.get_logger())
        self.ultima_latencia_ms = 0.0

        # Thread dedicada para inferência YOLO assíncrona (não bloqueia o controle)
        self.yolo_lock = threading.Lock()
        self.ultimas_deteccoes = []
        self.rgb_para_inferencia = None
        self.novo_rgb_evento = threading.Event()
        self.thread_yolo_ativa = True
        self.thread_yolo = threading.Thread(target=self._loop_inferencia_yolo, daemon=True)
        self.thread_yolo.start()

        # Subscrições
        self.subscription = self.create_subscription(
            Image, self.depth_topic, self.image_callback, 10
        )
        self.rgb_subscription = self.create_subscription(
            Image, self.rgb_topic, self.rgb_callback, 10
        )
        self.pose_subscription = self.create_subscription(
            TFMessage, f'/world/{world_name}/pose/info', self.pose_callback, 10
        )
        self.info_subscription = self.create_subscription(
            CameraInfo, self.info_topic, self.camera_info_callback, 10
        )
        self.cmd_pub = self.create_publisher(Twist, self.cmd_topic, 10)
        # Imagem anotada (caixas + Z + margens + gap). O run_bridge.sh a leva ao Gazebo,
        # onde o painel "ImageDisplay" do mundo worlds/yolo_semantic.sdf a exibe.
        self.anotada_pub = self.create_publisher(Image, self.anotada_topic, 5)
        self.periodo_anotada = 1.0 / hz_anotada if hz_anotada > 0 else float('inf')
        self.ultima_anotada = 0.0

        # Watchdog
        self.watchdog = self.create_timer(0.1, self.sensor_watchdog)

        # --- PARÂMETROS DE NAVEGAÇÃO COMPATÍVEIS COM GAP_PHASE35 ---
        self.DIST_OBSTACULO       = 0.70   # Profundidade mínima p/ considerar coluna livre (m)
        self.DIST_GATILHO_RECUO   = 0.60   # Distância frontal p/ iniciar manobra de desvio (m)
        self.LARGURA_ROBO_PX      = 40     # Largura mínima do gap em pixels
        self.VX_MAX               = 0.30   # Velocidade linear máxima (m/s)
        self.VX_MIN               = 0.15   # Velocidade linear mínima (m/s)
        self.WZ_VARREDURA         = 0.65   # Velocidade angular de varredura (rad/s)
        self.WZ_GIRO_MAX          = 0.80   # Velocidade angular máxima de alinhamento (rad/s)
        self.TEMPO_RECUO_INICIAL  = 1.5    # Tempo de recuo (s)
        self.MAX_TENTATIVAS_RECUO = 3

        self.W_LARG               = 0.40
        self.W_PROF               = 0.60
        # FOV horizontal: começa com o valor da câmera simulada (urdf/tigo.sdf: 1.047 rad = 60 graus)
        # e é substituído pelo valor calculado do camera_info (camera_info_callback).
        # Antes era 87 graus fixos (HP60C real), o que distorcia ângulos e margens no Gazebo.
        self.FOV_H                = math.radians(fov_graus)
        self.fov_calibrado        = False

        # Parâmetros Semânticos
        self.DIST_AVISO_SEMANTICO = 2.5    # Distância máxima de influência semântica (m)
        self.DIST_CRITICA_SEMANTICA = 1.0  # Distância de bloqueio forçado (m)

        # Varredura quando não há saída (ver --varredura)
        self.MODO_VARREDURA       = varredura           # 360 ou 180
        self.ANGULO_LADO          = math.radians(90.0)  # giro para cada lado no modo 180
        self.MEMORIA_VALIDADE_S   = memoria_s           # idade máxima de um gap lembrado (s)
        self.MEMORIA_DIST_M       = memoria_m           # distância máxima de onde foi visto (m)
        self.ANGULO_BLOQUEIO      = math.radians(20.0)  # ignora gaps na direção em que travou

        # Perfil de obstáculos (ver --perfil)
        self.MODO_PERFIL          = perfil               # 'altura' ou 'faixa'
        self.CAM_ALTURA           = cam_altura           # m, câmera até o chão (tigo.sdf: 0,041 + 0,12)
        self.H_MIN                = obst_h_min           # m: abaixo disso é chão
        self.H_MAX                = obst_h_max           # m: acima disso o robô passa por baixo
        self.ROBO_LARGURA         = 0.22                 # m (caixa de colisão do tigo.sdf)
        self.MARGEM_LATERAL       = 0.05                 # m de folga de cada lado no corredor frontal
        self.ALCANCE_LIVRE        = 10.0                 # m: coluna sem obstáculo vale isso
        self.altura_chao_est      = None

        # --- ESTADO ---
        self.estado               = 'NAVEGANDO'
        self.tempo_inicio_estado  = time.time()
        self.ultimo_print         = time.time()
        self.ultimo_diagnostico   = 0.0
        self.ultimo_erro_camera   = 0.0
        self.ultimo_erro_sensor   = 0.0
        self.ultimo_watchdog_log  = 0.0
        self.ultima_imagem_valida = time.monotonic()
        self.tentativas_recuo     = 0
        self.yaw_atual            = None
        self.yaw_ultima_varredura = None
        self.progresso_varredura  = 0.0
        self.direcao_varredura    = 1.0
        self.alvo_yaw             = None
        self.melhor_gap_score     = -1.0
        self.x_atual              = None
        self.y_atual              = None
        self.memoria_gaps         = []    # gaps vistos navegando: yaw no mundo, score, t, x, y
        self.yaw_bloqueio         = None  # direção em que o robô travou
        self.giro_varredura       = 0.0   # giro acumulado no VARRENDO_LADOS (rad, + = esquerda)
        self.fase_varredura       = 0     # 1 = indo para a direita, 2 = indo para a esquerda
        self.larg_ultima_imagem   = 640
        self.ultimo_gui_draw      = 0.0

        # Buffer RGB
        self.latest_rgb_cv        = None
        self.latest_rgb_time      = 0.0
        self.deteccoes_atuais     = []

        # Último comando e gap escolhido (para a imagem anotada e o registro)
        self.ultimo_vx            = 0.0
        self.ultimo_wz            = 0.0
        self.gap_escolhido        = None
        self.colunas_infladas     = []

        # Registro de resultados
        self.registrador = None
        if log_dir:
            self.registrador = RegistradorResultados(log_dir, {
                'inicio': datetime.now().isoformat(timespec='seconds'),
                'mundo': world_name,
                'modelo': model_name,
                'conf_min': conf_thresh,
                'imgsz': imgsz,
                'todas_classes': todas_classes,
                'fov_inicial_graus': fov_graus,
                'margens_classe_m': DetectorYOLO.MARGENS_CLASSE,
                'dist_aviso_semantico_m': self.DIST_AVISO_SEMANTICO,
                'dist_critica_semantica_m': self.DIST_CRITICA_SEMANTICA,
                'yolo_ativo': self.detector.ativo,
                'varredura_graus': self.MODO_VARREDURA,
                'memoria_validade_s': self.MEMORIA_VALIDADE_S,
                'memoria_dist_m': self.MEMORIA_DIST_M,
                # deteccoes.csv (angulo_graus): positivo = à esquerda do robô. Execuções
                # anteriores a 17/12/2026 (sem esta chave) gravaram o sinal invertido.
                'angulo_positivo': 'esquerda',
                'perfil': self.MODO_PERFIL,
                'cam_altura_m': self.CAM_ALTURA,
                'obst_h_min_m': self.H_MIN,
                'obst_h_max_m': self.H_MAX,
            })
            self.get_logger().info(f"[LOG] Registrando resultados em: {log_dir}")

        self.get_logger().info("=============================================================")
        self.get_logger().info("  TIGO - YOLO + Profundidade + Desvio Semântico (v3.0)       ")
        self.get_logger().info(f"  Dist Obstáculo={self.DIST_OBSTACULO}m | Min Gap={self.LARGURA_ROBO_PX}px")
        self.get_logger().info(f"  GUI: {'Ativada' if self.show_gui else 'Desativada (Modo Terminal)'}")
        self.get_logger().info("=============================================================")

    # ------------------------------------------------------------------
    # Comandos
    # ------------------------------------------------------------------
    def publicar_cmd(self, vx, vy, wz):
        msg = Twist()
        msg.linear.x  = float(vx)
        msg.linear.y  = float(vy)
        msg.angular.z = float(wz)
        self.ultimo_vx = float(vx)
        self.ultimo_wz = float(wz)
        if rclpy.ok():
            self.cmd_pub.publish(msg)

    def parar(self):
        self.publicar_cmd(0.0, 0.0, 0.0)

    # ------------------------------------------------------------------
    # Watchdog de Sensor
    # ------------------------------------------------------------------
    def sensor_watchdog(self):
        if time.monotonic() - self.ultima_imagem_valida > 1.2:
            self.parar()
            agora = time.monotonic()
            if agora - self.ultimo_watchdog_log > 2.0:
                self.get_logger().error(
                    "Sem imagem de profundidade recente; robô parado por segurança."
                )
                self.ultimo_watchdog_log = agora

    # ------------------------------------------------------------------
    # Utilitários Angulares
    # ------------------------------------------------------------------
    @staticmethod
    def diferenca_angular(destino, origem):
        return math.atan2(math.sin(destino - origem), math.cos(destino - origem))

    def coluna_para_angulo(self, coluna, larg):
        # Coluna à esquerda da imagem = ângulo positivo (para a esquerda, como o yaw do ROS)
        return (0.5 - coluna / larg) * self.FOV_H

    # ------------------------------------------------------------------
    # Worker Thread de Inferência YOLO Assíncrona
    # ------------------------------------------------------------------
    def _loop_inferencia_yolo(self):
        """Loop de alta velocidade executado em paralelo sem atrasar o controle."""
        while self.thread_yolo_ativa and rclpy.ok():
            if not self.novo_rgb_evento.wait(timeout=0.2):
                continue
            self.novo_rgb_evento.clear()

            with self.yolo_lock:
                frame = None if self.rgb_para_inferencia is None else self.rgb_para_inferencia.copy()

            if frame is None or not self.thread_yolo_ativa:
                continue

            deteccoes, latencia_ms = self.detector.detectar(frame)

            with self.yolo_lock:
                self.ultimas_deteccoes = deteccoes
                self.ultima_latencia_ms = latencia_ms
            if self.registrador:
                self.registrador.registrar_latencia(latencia_ms)

    # ------------------------------------------------------------------
    # Conversão de Imagens ROS (Compatível com NumPy 1.x e 2.x)
    # ------------------------------------------------------------------
    @staticmethod
    def converter_imagem_ros(msg, modo='bgr'):
        """Converte sensor_msgs/Image sem cv_bridge para compatibilidade universal."""
        h, w = msg.height, msg.width
        enc = msg.encoding.lower()

        if modo == 'bgr':
            if enc == 'rgb8':
                arr = np.frombuffer(msg.data, dtype=np.uint8).reshape((h, w, 3))
                return cv2.cvtColor(arr, cv2.COLOR_RGB2BGR)
            elif enc == 'bgr8':
                return np.frombuffer(msg.data, dtype=np.uint8).reshape((h, w, 3))
            elif enc == 'rgba8':
                arr = np.frombuffer(msg.data, dtype=np.uint8).reshape((h, w, 4))
                return cv2.cvtColor(arr, cv2.COLOR_RGBA2BGR)
            elif enc == 'bgra8':
                arr = np.frombuffer(msg.data, dtype=np.uint8).reshape((h, w, 4))
                return cv2.cvtColor(arr, cv2.COLOR_BGRA2BGR)
            elif enc in ['mono8', '8uc1']:
                arr = np.frombuffer(msg.data, dtype=np.uint8).reshape((h, w))
                return cv2.cvtColor(arr, cv2.COLOR_GRAY2BGR)
            else:
                arr = np.frombuffer(msg.data, dtype=np.uint8)
                if arr.size == h * w * 3:
                    return arr.reshape((h, w, 3))
                elif arr.size == h * w * 4:
                    return cv2.cvtColor(arr.reshape((h, w, 4)), cv2.COLOR_RGBA2BGR)
                return arr.reshape((h, w, -1))
        else: # modo == 'depth'
            if enc in ['32fc1', 'float32', '32f', 'passthrough']:
                return np.frombuffer(msg.data, dtype=np.float32).reshape((h, w))
            elif enc in ['16uc1', 'uint16', 'mono16']:
                arr = np.frombuffer(msg.data, dtype=np.uint16).reshape((h, w))
                return arr.astype(np.float32) / 1000.0
            else:
                try:
                    return np.frombuffer(msg.data, dtype=np.float32).reshape((h, w))
                except Exception:
                    arr = np.frombuffer(msg.data, dtype=np.uint16).reshape((h, w))
                    return arr.astype(np.float32) / 1000.0

    # ------------------------------------------------------------------
    # Callbacks
    # ------------------------------------------------------------------
    def rgb_callback(self, msg):
        try:
            rgb = self.converter_imagem_ros(msg, modo='bgr')
            self.latest_rgb_cv = rgb
            self.latest_rgb_time = time.time()
            with self.yolo_lock:
                self.rgb_para_inferencia = rgb
            self.novo_rgb_evento.set()
        except Exception:
            pass

    def camera_info_callback(self, msg):
        """FOV_H = 2 * atan(largura / (2 * fx)), onde fx = K[0] (distância focal em pixels)."""
        fx = float(msg.k[0])
        cx = float(msg.k[2])
        if fx <= 0.0 or msg.width == 0:
            return
        # Validação: o ponto principal (cx) precisa estar perto do centro da imagem;
        # caso contrário a matriz K não corresponde à resolução publicada e é descartada.
        if abs(cx - msg.width / 2.0) > 0.1 * msg.width:
            if not getattr(self, '_aviso_info_invalido', False):
                self.get_logger().warn(
                    f"[CAMERA] camera_info inconsistente (cx={cx:.0f} para largura {msg.width}px); "
                    f"mantendo FOV={math.degrees(self.FOV_H):.1f} graus."
                )
                self._aviso_info_invalido = True
            return
        fov = 2.0 * math.atan(msg.width / (2.0 * fx))
        if not self.fov_calibrado or abs(fov - self.FOV_H) > 1e-3:
            self.get_logger().info(
                f"[CAMERA] FOV horizontal do camera_info: {math.degrees(fov):.1f} graus "
                f"(largura={msg.width}px, fx={fx:.1f})"
            )
        self.FOV_H = fov
        self.fov_calibrado = True

    def pose_callback(self, msg):
        tigo_pose = next(
            (t for t in msg.transforms if t.child_frame_id == 'tigo'),
            None,
        )
        if tigo_pose is None:
            return

        q = tigo_pose.transform.rotation
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )

        varrendo = self.estado in ('VARRENDO_360', 'VARRENDO_LADOS')
        if varrendo and self.yaw_ultima_varredura is not None:
            delta = self.diferenca_angular(yaw, self.yaw_ultima_varredura)
            self.progresso_varredura += self.direcao_varredura * delta
            self.giro_varredura += delta

        self.yaw_atual = yaw
        self.x_atual = tigo_pose.transform.translation.x
        self.y_atual = tigo_pose.transform.translation.y
        if varrendo:
            self.yaw_ultima_varredura = yaw

    def iniciar_varredura(self, estado, direcao):
        if self.yaw_atual is None:
            return False
        self.estado = estado
        self.direcao_varredura   = direcao
        self.progresso_varredura = 0.0
        self.giro_varredura      = 0.0
        self.fase_varredura      = 1
        self.yaw_ultima_varredura = self.yaw_atual
        self.tempo_inicio_estado = time.time()
        return True

    # ------------------------------------------------------------------
    # Fusão Semântica: Extração de Profundidade dos Bounding Boxes
    # ------------------------------------------------------------------
    def extrair_profundidade_deteccoes(self, deteccoes, depth_array):
        alt, larg = depth_array.shape
        objetos = []

        for d in deteccoes:
            x1, y1, x2, y2 = d['box']
            x1 = max(0, min(larg - 1, x1))
            x2 = max(0, min(larg - 1, x2))
            y1 = max(0, min(alt - 1, y1))
            y2 = max(0, min(alt - 1, y2))

            if x2 <= x1 or y2 <= y1:
                continue

            # Região central do box (evita bordas)
            cx1 = int(x1 + (x2 - x1) * 0.2)
            cx2 = int(x2 - (x2 - x1) * 0.2)
            cy1 = int(y1 + (y2 - y1) * 0.2)
            cy2 = int(y2 - (y2 - y1) * 0.2)

            roi = depth_array[cy1:cy2, cx1:cx2]
            validos = roi[(roi > 0.08) & (roi <= 10.0)]

            if validos.size > 0:
                dist_z = float(np.percentile(validos, 20))
            else:
                roi_full = depth_array[y1:y2, x1:x2]
                val_full = roi_full[(roi_full > 0.08) & (roi_full <= 10.0)]
                dist_z = float(np.percentile(val_full, 20)) if val_full.size > 0 else 999.0

            centro_x = (x1 + x2) / 2.0
            angulo = self.coluna_para_angulo(centro_x, larg)

            objetos.append({
                'box': (x1, y1, x2, y2),
                'class': d['class'],
                'conf': d['conf'],
                'margin_m': d['margin_m'],
                'relevante': d.get('relevante', True),
                'dist_z': dist_z,
                'angulo': angulo,
                'centro_x': centro_x
            })

        return objetos

    # ------------------------------------------------------------------
    # Inflação Semântica no Perfil de Profundidade
    # ------------------------------------------------------------------
    def aplicar_inflacao_semantica(self, perfil_bruto, objetos, larg):
        perfil_mod = np.copy(perfil_bruto)
        obstaculos_criticos = []
        self.colunas_infladas = []

        for obj in objetos:
            if not obj.get('relevante', True):
                continue  # classe fora do dicionário de margens: não altera a navegação
            z = obj['dist_z']
            if z > self.DIST_AVISO_SEMANTICO or z <= 0.08:
                continue

            x1, y1, x2, y2 = obj['box']
            margem_m = obj['margin_m']

            # Converte margem métrica em pixels na distância do objeto
            delta_px = int((margem_m / max(z * self.FOV_H, 0.1)) * larg)
            c_ini = max(0, x1 - delta_px)
            c_fim = min(larg, x2 + delta_px)
            self.colunas_infladas.append((c_ini, c_fim, z < self.DIST_CRITICA_SEMANTICA))

            if z < self.DIST_CRITICA_SEMANTICA:
                # Bloqueio forçado: garante que nenhum gap passe por este obstáculo
                perfil_mod[c_ini:c_fim] = np.minimum(perfil_mod[c_ini:c_fim], 0.20)
                obstaculos_criticos.append(obj)
            else:
                # Penalização virtual: reduz a profundidade para favorecer outros caminhos
                perfil_mod[c_ini:c_fim] = np.minimum(perfil_mod[c_ini:c_fim], z * 0.70)

        return perfil_mod, obstaculos_criticos

    # ------------------------------------------------------------------
    # Detecção e Avaliação de Gaps (Compatível com gap_phase35)
    # ------------------------------------------------------------------
    def detectar_gaps(self, perfil, larg):
        gaps = []
        em_gap = False
        inicio = 0

        for i in range(larg):
            if perfil[i] > self.DIST_OBSTACULO:
                if not em_gap:
                    em_gap = True
                    inicio = i
            elif em_gap:
                em_gap = False
                if (i - inicio) >= self.LARGURA_ROBO_PX:
                    gaps.append((inicio, i, float(np.mean(perfil[inicio:i])), i - inicio))

        if em_gap and (larg - inicio) >= self.LARGURA_ROBO_PX:
            gaps.append((inicio, larg, float(np.mean(perfil[inicio:larg])), larg - inicio))

        return gaps

    def _score_gap(self, largura_px, z_medio, larg_total):
        larg_norm = min(largura_px / larg_total, 1.0)
        prof_norm = min(z_medio / 10.0, 1.0)
        return self.W_LARG * larg_norm + self.W_PROF * prof_norm

    def avaliar_gaps(self, perfil, larg, obstaculos_criticos=None):
        gaps = self.detectar_gaps(perfil, larg)
        if not gaps:
            return 0.0, None

        melhor_gap = None
        melhor_score = -1.0

        for g in gaps:
            g_inicio, g_fim, z_medio, g_larg = g
            score = self._score_gap(g_larg, z_medio, larg)

            # Penalização semântica adicional para gaps alinhados a obstáculos críticos
            if obstaculos_criticos:
                centro_px = (g_inicio + g_fim) / 2.0
                angulo_gap = self.coluna_para_angulo(centro_px, larg)
                for obs in obstaculos_criticos:
                    d_theta = abs(self.diferenca_angular(angulo_gap, obs['angulo']))
                    if d_theta < math.radians(20.0):
                        score -= 0.35 * (1.0 - d_theta / math.radians(20.0))

            if score > melhor_score:
                melhor_score = score
                melhor_gap = g

        return melhor_score, melhor_gap

    def gap_lateral_imediato(self, perfil, larg):
        if self.yaw_atual is None:
            return None

        gaps = self.detectar_gaps(perfil, larg)
        zona_central_inicio = int(larg * 0.30)
        zona_central_fim    = int(larg * 0.70)

        melhor_score = -1.0
        melhor_yaw   = None

        for g_inicio, g_fim, z_medio, g_larg in gaps:
            centro_px = (g_inicio + g_fim) / 2.0
            if centro_px < zona_central_inicio or centro_px > zona_central_fim:
                score = self._score_gap(g_larg, z_medio, larg)
                if score > melhor_score:
                    melhor_score = score
                    angulo_relativo = self.coluna_para_angulo(centro_px, larg)
                    melhor_yaw = self.yaw_atual + angulo_relativo

        return melhor_yaw

    def registrar_gap_varredura(self, perfil, larg):
        if self.yaw_atual is None:
            return

        gaps = self.detectar_gaps(perfil, larg)
        if not gaps:
            return

        for g_inicio, g_fim, z_medio, g_larg in gaps:
            score = self._score_gap(g_larg, z_medio, larg)
            if score > self.melhor_gap_score:
                self.melhor_gap_score = score
                centro_px = (g_inicio + g_fim) / 2.0
                angulo_relativo = self.coluna_para_angulo(centro_px, larg)
                self.alvo_yaw = self.yaw_atual + angulo_relativo

    # ------------------------------------------------------------------
    # Memória de gaps (modo --varredura 180)
    # ------------------------------------------------------------------
    def memorizar_gaps(self, perfil, larg, tempo_atual):
        """Guarda os gaps vistos navegando, com a direção no mundo e o lugar onde foram vistos."""
        if self.yaw_atual is None or self.x_atual is None:
            return
        self.memoria_gaps = [g for g in self.memoria_gaps
                             if tempo_atual - g['t'] <= self.MEMORIA_VALIDADE_S]
        for g_inicio, g_fim, z_medio, g_larg in self.detectar_gaps(perfil, larg):
            centro_px = (g_inicio + g_fim) / 2.0
            self.memoria_gaps.append({
                'yaw': self.yaw_atual + self.coluna_para_angulo(centro_px, larg),
                'score': self._score_gap(g_larg, z_medio, larg),
                't': tempo_atual, 'x': self.x_atual, 'y': self.y_atual,
            })

    def escolher_gap_memoria(self, tempo_atual):
        """Melhor gap lembrado ainda válido, a até 90 graus para cada lado e fora da direção
        em que o robô travou. A memória é esvaziada: se esse gap falhar, o próximo bloqueio
        faz uma varredura nova."""
        if self.yaw_atual is None or self.x_atual is None:
            return None
        validos = []
        for g in self.memoria_gaps:
            if tempo_atual - g['t'] > self.MEMORIA_VALIDADE_S:
                continue
            if math.hypot(self.x_atual - g['x'], self.y_atual - g['y']) > self.MEMORIA_DIST_M:
                continue
            if abs(self.diferenca_angular(g['yaw'], self.yaw_atual)) > self.ANGULO_LADO:
                continue
            if (self.yaw_bloqueio is not None and
                    abs(self.diferenca_angular(g['yaw'], self.yaw_bloqueio)) < self.ANGULO_BLOQUEIO):
                continue
            validos.append(g)
        self.memoria_gaps = []
        if not validos:
            return None
        return max(validos, key=lambda g: g['score'])

    # ------------------------------------------------------------------
    # Perfil de obstáculos (profundidade -> distância por coluna)
    # ------------------------------------------------------------------
    def perfil_por_faixa(self, depth_array):
        """Método anterior: só a faixa horizontal do meio da imagem (--perfil faixa)."""
        alt, larg = depth_array.shape
        centro_x = larg // 2
        # 1. Medição frontal central de segurança
        y_inicio = int(alt * 0.25)
        y_fim    = int(alt * 0.75)
        x_inicio = max(0, int(centro_x - larg * 0.20))
        x_fim    = min(larg, int(centro_x + larg * 0.20))
        faixa_frontal = depth_array[y_inicio:y_fim, x_inicio:x_fim]
        frontal_valido = faixa_frontal[(faixa_frontal > 0.08) & (faixa_frontal <= 10.0)]
        dist_frontal = float(np.percentile(frontal_valido, 5)) if frontal_valido.size else None

        # 2. Perfil de profundidade geométrico
        faixa_central = depth_array[int(alt * 0.35):int(alt * 0.65), :]
        coluna_valida = (faixa_central > 0.08) & (faixa_central <= 10.0)
        contagem_colunas = np.sum(coluna_valida, axis=0)
        profundidades_ordenadas = np.sort(np.where(coluna_valida, faixa_central, np.inf), axis=0)
        indices_p10 = np.maximum(np.ceil(contagem_colunas * 0.1).astype(int) - 1, 0)
        perfil = profundidades_ordenadas[indices_p10, np.arange(larg)]
        perfil[contagem_colunas == 0] = 0.0
        return dist_frontal, perfil

    def perfil_por_altura(self, depth_array):
        """Obstáculos pela altura em relação ao chão (mesmo método do gap_phase35.py físico).

        Retorna (dist_frontal, perfil): dist_frontal é o obstáculo mais próximo no corredor da
        largura do robô; perfil[coluna] é o obstáculo mais próximo naquela coluna (m à frente).
        """
        alt, larg = depth_array.shape
        # Câmera ideal do Gazebo: pixels quadrados, centro óptico no meio da imagem.
        fx = (larg / 2.0) / math.tan(self.FOV_H / 2.0)
        u_n = ((np.arange(larg, dtype=np.float32) - larg / 2.0) / fx)[np.newaxis, :]
        v_n = ((np.arange(alt, dtype=np.float32) - alt / 2.0) / fx)[:, np.newaxis]

        Z = depth_array                       # m à frente (câmera nivelada)
        valido = (Z > 0.08) & (Z < 9.9)
        X = u_n * Z                           # m para a direita
        altura = self.CAM_ALTURA - v_n * Z    # m acima do chão (Y da imagem cresce para baixo)
        obst = valido & (altura > self.H_MIN) & (altura < self.H_MAX)

        # Altura do chão estimada nas linhas de baixo (deve dar ~0; confere a CAM_ALTURA)
        baixo = valido[int(alt * 0.85):, :]
        if np.count_nonzero(baixo) > 50:
            self.altura_chao_est = float(np.median(altura[int(alt * 0.85):, :][baixo]))

        with np.errstate(all='ignore'):
            perfil = np.min(np.where(obst, Z, np.inf), axis=0)
        perfil = np.where(np.isfinite(perfil), perfil, self.ALCANCE_LIVRE).astype(np.float32)
        # Coluna sem nenhuma leitura válida (ex.: algo colado na lente): trata como bloqueada.
        perfil[np.sum(valido, axis=0) == 0] = 0.0

        no_corredor = obst & (np.abs(X) < self.ROBO_LARGURA / 2.0 + self.MARGEM_LATERAL)
        dist_frontal = float(np.min(Z[no_corredor])) if np.any(no_corredor) else self.ALCANCE_LIVRE
        return dist_frontal, perfil

    # ------------------------------------------------------------------
    # Loop Principal (Image Callback)
    # ------------------------------------------------------------------
    def image_callback(self, msg):
        try:
            depth_image = self.converter_imagem_ros(msg, modo='depth')
        except Exception as exc:
            self.parar()
            tempo_atual = time.time()
            if tempo_atual - self.ultimo_erro_camera > 2.0:
                self.get_logger().error(f"Falha ao converter profundidade: {exc}")
                self.ultimo_erro_camera = tempo_atual
            return

        depth_array = np.array(depth_image, dtype=np.float32)
        if depth_array.ndim != 2 or not depth_array.size:
            self.parar()
            return

        self.ultima_imagem_valida = time.monotonic()

        # Conversão mm -> m
        validos = depth_array[np.isfinite(depth_array) & (depth_array > 0.0)]
        if len(validos) > 0 and np.percentile(validos, 90) > 100.0:
            depth_array /= 1000.0

        depth_array[np.isinf(depth_array)] = 10.0
        depth_array[np.isnan(depth_array)] = 0.0

        alt, larg = depth_array.shape
        self.larg_ultima_imagem = larg
        centro_x = larg // 2
        tempo_atual = time.time()

        if self.MODO_PERFIL == 'altura':
            dist_frontal, perfil = self.perfil_por_altura(depth_array)
        else:
            dist_frontal, perfil = self.perfil_por_faixa(depth_array)

        # 3. Leitura instantânea e assíncrona das detecções YOLO (zero latência)
        with self.yolo_lock:
            deteccoes_raw = list(self.ultimas_deteccoes)

        objetos = self.extrair_profundidade_deteccoes(deteccoes_raw, depth_array)
        self.deteccoes_atuais = objetos

        # Aplica desvio semântico no perfil
        perfil_semantico, obstaculos_criticos = self.aplicar_inflacao_semantica(perfil, objetos, larg)

        # Diagnóstico periódico no terminal
        if tempo_atual - self.ultimo_diagnostico > 1.0:
            dist_str = f"{dist_frontal:.2f}m" if dist_frontal is not None else "N/A"
            yolo_str = f"YOLO: {len(objetos)} objs" if self.detector.ativo else "YOLO: Desativado"
            if self.MODO_PERFIL == 'altura':
                chao_str = ("" if self.altura_chao_est is None
                            else f" | chão a {self.altura_chao_est * 100:+.1f} cm (ideal ~0)")
                self.get_logger().info(
                    f"[STATUS] Estado={self.estado} | Frontal={dist_str} | {yolo_str}{chao_str}"
                )
            else:
                self.get_logger().info(
                    f"[STATUS] Estado={self.estado} | Frontal P5={dist_str} | {yolo_str}"
                )
            self.ultimo_diagnostico = tempo_atual

        self.gap_escolhido = None
        self.executar_maquina_estados(dist_frontal, perfil_semantico, obstaculos_criticos,
                                      objetos, larg, centro_x, tempo_atual)

        # Pós-processamento executado em TODO ciclo (antes, os 'return' da máquina de estados
        # impediam que a GUI fosse desenhada nos ciclos de desvio rápido).
        with self.yolo_lock:
            latencia = self.ultima_latencia_ms
        if self.registrador:
            self.registrador.registrar_ciclo(self.estado, dist_frontal, self.ultimo_vx, self.ultimo_wz,
                                             objetos, len(obstaculos_criticos), latencia, self.FOV_H)

        precisa_gui = self.show_gui and (tempo_atual - self.ultimo_gui_draw > 0.05)
        precisa_topico = (tempo_atual - self.ultima_anotada >= self.periodo_anotada
                          and self.anotada_pub.get_subscription_count() > 0)
        precisa_frame = self.registrador is not None and bool(objetos)
        if precisa_gui or precisa_topico or precisa_frame:
            imagem = self.montar_imagem_anotada(depth_array, objetos, dist_frontal, latencia)
            if precisa_topico:
                self.publicar_imagem_anotada(imagem, msg.header)
                self.ultima_anotada = tempo_atual
            if precisa_frame:
                self.registrador.talvez_salvar_frame(imagem, objetos)
            if precisa_gui:
                self.mostrar_gui(imagem)
                self.ultimo_gui_draw = tempo_atual

    # ------------------------------------------------------------------
    # Máquina de Estados (lógica de navegação inalterada em relação à v2)
    # ------------------------------------------------------------------
    def executar_maquina_estados(self, dist_frontal, perfil_semantico, obstaculos_criticos,
                                 objetos, larg, centro_x, tempo_atual):
        # ==============================================================
        # MÁQUINA DE ESTADOS (TOTALMENTE REATIVA E RESILIENTE)
        # ==============================================================
        if self.estado == 'NAVEGANDO':
            # Se a leitura frontal for None ou extremamente distante, ainda assim navega pelo perfil
            frontal_critico = (dist_frontal is not None and dist_frontal < self.DIST_GATILHO_RECUO)

            if frontal_critico:
                # Obstáculo físico imediato na frente (< 0.60m)
                # Procura se há gap lateral na imagem para desviar diretamente
                gaps_disponiveis = self.detectar_gaps(perfil_semantico, larg)
                gaps_laterais = [
                    g for g in gaps_disponiveis
                    if ((g[0] + g[1]) / 2.0 < larg * 0.35 or (g[0] + g[1]) / 2.0 > larg * 0.65)
                ]

                if gaps_laterais:
                    # Escolhe o gap lateral com melhor score e vira diretamente para ele
                    melhor_lateral = max(gaps_laterais, key=lambda g: self._score_gap(g[3], g[2], larg))
                    self.gap_escolhido = melhor_lateral
                    centro_lat = (melhor_lateral[0] + melhor_lateral[1]) / 2.0
                    erro_lat = (centro_x - centro_lat) / (larg / 2.0)
                    wz = math.copysign(min(abs(erro_lat) * 1.2, self.WZ_GIRO_MAX), erro_lat)
                    self.publicar_cmd(0.05, 0.0, wz)
                    self.get_logger().warn(
                        f"[DESVIO RÁPIDO] Frontal={dist_frontal:.2f}m. Contornando lateralmente (Wz={wz:.2f}rad/s)."
                    )
                else:
                    # Sem gap lateral visível: recua para abrir ângulo
                    self.yaw_bloqueio = self.yaw_atual
                    self.estado = 'RECUANDO'
                    self.tempo_inicio_estado = tempo_atual
                    self.tentativas_recuo = 1
                    self.publicar_cmd(-0.16, 0.0, 0.0)
                    self.get_logger().warn(
                        f"[RECUO] Frontal={dist_frontal:.2f}m sem gap lateral visível. Recuando com segurança..."
                    )
                return

            # Navegação normal: o desvio semântico do YOLO já inflacionou os obstáculos no perfil!
            pontuacao, melhor_gap = self.avaliar_gaps(perfil_semantico, larg, obstaculos_criticos)

            if self.MODO_VARREDURA == 180:
                self.memorizar_gaps(perfil_semantico, larg, tempo_atual)

            if melhor_gap:
                self.tentativas_recuo = 0
                self.gap_escolhido = melhor_gap
                g_inicio, g_fim, z_medio, g_larg = melhor_gap
                g_centro = (g_inicio + g_fim) / 2.0

                erro = (centro_x - g_centro) / (larg / 2.0)
                vx   = max(self.VX_MIN, self.VX_MAX * (1.0 - 0.6 * abs(erro)))
                wz   = 0.65 * erro
                self.publicar_cmd(vx, 0.0, wz)

                if tempo_atual - self.ultimo_print > 0.5:
                    sem_info = f" | YOLO={len(objetos)} objs" if objetos else ""
                    self.get_logger().info(
                        f"[NAVEGANDO] Vx={vx:.2f}m/s | Wz={wz:.2f}rad/s | Gap={g_larg}px | Z={z_medio:.2f}m{sem_info}"
                    )
                    self.ultimo_print = tempo_atual
            else:
                # Sem gap frontal: gira suavemente procurando abertura
                self.publicar_cmd(0.0, 0.0, 0.45)
                if tempo_atual - self.ultimo_print > 1.0:
                    self.get_logger().warn("[PROCURANDO GAP] Girando suavemente para encontrar corredor navegável...")
                    self.ultimo_print = tempo_atual

        elif self.estado == 'RECUANDO':
            duracao_recuo = min(
                self.TEMPO_RECUO_INICIAL + 0.3 * (self.tentativas_recuo - 1),
                2.2,
            )
            if tempo_atual - self.tempo_inicio_estado < duracao_recuo:
                self.publicar_cmd(-0.16, 0.0, 0.0)
            else:
                self.parar()
                self.melhor_gap_score = -1.0
                self.alvo_yaw = None
                if self.MODO_VARREDURA == 180:
                    lembrado = self.escolher_gap_memoria(tempo_atual)
                    if lembrado is not None:
                        self.alvo_yaw = lembrado['yaw']
                        self.melhor_gap_score = lembrado['score']
                        self.get_logger().info(
                            f"[MEMÓRIA] Usando gap visto há {tempo_atual - lembrado['t']:.1f}s "
                            f"(score={lembrado['score']:.3f}). Alinhando..."
                        )
                        self.estado = 'ALINHANDO_GAP'
                        return
                    if self.iniciar_varredura('VARRENDO_LADOS', -1.0):
                        self.get_logger().info("[VARREDURA] Sem gap na memória: girando 90° para cada lado...")
                        return
                # Se pose estiver disponível usa varredura 360, senão gira por tempo
                if not self.iniciar_varredura('VARRENDO_360', 1.0):
                    self.estado = 'VARRENDO_TEMPO'
                    self.tempo_inicio_estado = tempo_atual

        elif self.estado == 'VARRENDO_TEMPO':
            # Escape rotacional por tempo (não depende de tópicos externos de pose)
            self.publicar_cmd(0.0, 0.0, self.WZ_VARREDURA)
            if tempo_atual - self.tempo_inicio_estado > 2.5:
                self.parar()
                self.estado = 'NAVEGANDO'

        elif self.estado == 'VARRENDO_LADOS':
            # Modo 180: 90 graus para a direita, depois até 90 graus para a esquerda
            self.registrar_gap_varredura(perfil_semantico, larg)
            if self.fase_varredura == 1:
                if self.giro_varredura > -self.ANGULO_LADO:
                    self.publicar_cmd(0.0, 0.0, -self.WZ_VARREDURA)
                    return
                self.fase_varredura = 2
            if self.giro_varredura < self.ANGULO_LADO:
                self.publicar_cmd(0.0, 0.0, self.WZ_VARREDURA)
                return

            self.parar()
            if self.alvo_yaw is not None:
                self.get_logger().info(
                    f"Melhor gap em ±90° (score={self.melhor_gap_score:.3f}). Alinhando..."
                )
                self.estado = 'ALINHANDO_GAP'
            else:
                self.get_logger().warn("[SEM GAP em ±90°] Varredura de 360° (último recurso)...")
                self.iniciar_varredura('VARRENDO_360', 1.0)

        elif self.estado == 'VARRENDO_360':
            self.registrar_gap_varredura(perfil_semantico, larg)

            if self.progresso_varredura < 2.0 * math.pi:
                self.publicar_cmd(0.0, 0.0, self.WZ_VARREDURA)
            else:
                self.parar()
                if self.alvo_yaw is None:
                    if self.tentativas_recuo < self.MAX_TENTATIVAS_RECUO:
                        self.tentativas_recuo += 1
                        self.get_logger().warn(
                            f"[SEM GAP] Novo recuo ({self.tentativas_recuo}/{self.MAX_TENTATIVAS_RECUO})..."
                        )
                        self.estado = 'RECUANDO'
                        self.tempo_inicio_estado = tempo_atual
                    else:
                        self.get_logger().error("[SEM GAP] Limite de tentativas atingido. Robô parado.")
                        self.estado = 'BLOQUEADO'
                else:
                    self.get_logger().info(
                        f"Melhor gap encontrado (score={self.melhor_gap_score:.3f}). Alinhando..."
                    )
                    self.estado = 'ALINHANDO_GAP'

        elif self.estado == 'ALINHANDO_GAP':
            if self.alvo_yaw is None or self.yaw_atual is None:
                self.estado = 'NAVEGANDO'
                return

            diferenca = self.diferenca_angular(self.alvo_yaw, self.yaw_atual)

            if abs(diferenca) > 0.05:
                wz = math.copysign(min(abs(diferenca) * 1.5, self.WZ_GIRO_MAX), diferenca)
                self.publicar_cmd(0.0, 0.0, wz)
            else:
                self.parar()
                self.tentativas_recuo = 0
                self.get_logger().info("Alinhamento concluído. Retomando navegação.")
                self.estado = 'NAVEGANDO'

        elif self.estado == 'BLOQUEADO':
            self.parar()

    # ------------------------------------------------------------------
    # Imagem Anotada (GUI OpenCV, tópico /yolo/annotated e frames salvos)
    # ------------------------------------------------------------------
    def montar_imagem_anotada(self, depth_array, objetos, dist_frontal, latencia_ms):
        """Desenha sobre a imagem RGB: faixas infladas, caixas do YOLO com Z, gap escolhido e status.

        Cores das caixas:  vermelho = crítico (Z < 1,0 m, direção bloqueada)
                           laranja  = penalizado (Z < 2,5 m, perfil reduzido para 0,7*Z)
                           verde    = detectado, ainda distante
                           cinza    = classe ignorada pela navegação (fora do dicionário)
        """
        alt, larg = depth_array.shape
        if self.latest_rgb_cv is not None:
            canvas = cv2.resize(self.latest_rgb_cv, (larg, alt)).copy()
        else:
            d_norm = np.clip(depth_array / 6.0 * 255.0, 0, 255).astype(np.uint8)
            canvas = cv2.applyColorMap(d_norm, cv2.COLORMAP_JET)

        # Faixas de colunas infladas pela margem semântica (translúcidas)
        if self.colunas_infladas:
            camada = canvas.copy()
            for c_ini, c_fim, critico in self.colunas_infladas:
                cor = (0, 0, 255) if critico else (0, 140, 255)
                cv2.rectangle(camada, (int(c_ini), 0), (int(c_fim), alt), cor, -1)
            canvas = cv2.addWeighted(camada, 0.22, canvas, 0.78, 0)

        # Gap escolhido (faixa verde na base + seta do centro da imagem até o centro do gap)
        if self.gap_escolhido is not None:
            g_ini, g_fim = int(self.gap_escolhido[0]), int(self.gap_escolhido[1])
            cv2.rectangle(canvas, (g_ini, alt - 18), (g_fim, alt - 6), (0, 200, 0), -1)
            cv2.arrowedLine(canvas, (larg // 2, alt - 30), ((g_ini + g_fim) // 2, alt - 70),
                            (0, 255, 0), 2, tipLength=0.25)

        for obj in objetos:
            x1, y1, x2, y2 = obj['box']
            z = obj['dist_z']
            if not obj.get('relevante', True):
                cor = (160, 160, 160)
            elif z < self.DIST_CRITICA_SEMANTICA:
                cor = (0, 0, 255)
            elif z < self.DIST_AVISO_SEMANTICO:
                cor = (0, 140, 255)
            else:
                cor = (0, 220, 0)
            cv2.rectangle(canvas, (x1, y1), (x2, y2), cor, 2)
            rotulo = f"{obj['class']} {obj['conf']:.2f} | Z={z:.2f}m"
            (tw, th), _ = cv2.getTextSize(rotulo, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 1)
            ty = y1 - 4 if y1 - th - 8 > 44 else y1 + th + 6   # não esconder atrás da barra de status
            ty = max(ty, 44 + th + 6)
            cv2.rectangle(canvas, (x1, ty - th - 4), (x1 + tw + 4, ty + 2), cor, -1)
            cv2.putText(canvas, rotulo, (x1 + 2, ty - 2), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 1)

        # Barra de status
        cv2.rectangle(canvas, (0, 0), (larg, 44), (30, 30, 30), -1)
        frontal = f"{dist_frontal:.2f}m" if dist_frontal is not None else "N/A"
        linha1 = f"Estado: {self.estado} | Frontal P5: {frontal} | Vx={self.ultimo_vx:.2f} Wz={self.ultimo_wz:.2f}"
        yolo = f"YOLO {latencia_ms:.0f} ms" if self.detector.ativo else "YOLO desativado"
        linha2 = f"{yolo} | objs={len(objetos)} | FOV={math.degrees(self.FOV_H):.1f} graus"
        cv2.putText(canvas, linha1, (8, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
        cv2.putText(canvas, linha2, (8, 37), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 255, 200), 1)
        return canvas

    def publicar_imagem_anotada(self, imagem_bgr, header):
        msg = Image()
        msg.header = header
        msg.height, msg.width = imagem_bgr.shape[:2]
        msg.encoding = 'bgr8'
        msg.is_bigendian = 0
        msg.step = msg.width * 3
        # array.array('B') em vez de bytes: o setter do rclpy aceita array 'B' sem validar
        # elemento por elemento. Com bytes, ele percorria ~900 mil valores por imagem e
        # derrubava o laço de controle de ~14 Hz para ~4 Hz.
        msg.data = array.array('B', np.ascontiguousarray(imagem_bgr).tobytes())
        self.anotada_pub.publish(msg)

    def mostrar_gui(self, imagem):
        try:
            cv2.imshow("TIGO Semantico", imagem)
            cv2.waitKey(1)
        except Exception as e:
            self.show_gui = False
            self.get_logger().warn(f"[GUI] Erro ao renderizar janela gráfica: {e}. Desativando GUI.")

    def destroy_node(self):
        self.thread_yolo_ativa = False
        self.novo_rgb_evento.set()
        self.parar()
        # 1º) salva os resultados – antes de qualquer espera que possa ser interrompida.
        if self.registrador:
            resumo = self.registrador.fechar({'fov_final_graus': round(math.degrees(self.FOV_H), 2),
                                              'fov_calibrado_por_camera_info': self.fov_calibrado})
            print(f"[LOG] Resumo salvo em {self.registrador.dir}/resumo.json: "
                  f"{json.dumps(resumo, ensure_ascii=False)}", flush=True)
            self.registrador = None
        # 2º) espera a thread de inferência terminar; sem isso o interpretador encerrava com a
        # thread do PyTorch ainda ativa ("terminate called without an active exception").
        try:
            self.thread_yolo.join(timeout=3.0)
        except KeyboardInterrupt:
            pass
        if self.show_gui:
            cv2.destroyAllWindows()
        super().destroy_node()


def main(args=None):
    parser = argparse.ArgumentParser(description="TIGO - YOLO + Profundidade + GAP")
    parser.add_argument('--model', type=str, default='yolov8n.pt', help='Modelo YOLO')
    parser.add_argument('--conf', type=float, default=0.35, help='Confiança mínima')
    parser.add_argument('--imgsz', type=int, default=320, help='Resolução de inferência do YOLO (px)')
    parser.add_argument('--gui', action='store_true', help='Ativa interface gráfica OpenCV')
    parser.add_argument('--fov-graus', type=float, default=60.0,
                        help='FOV horizontal inicial (graus); substituído pelo camera_info quando chegar')
    parser.add_argument('--todas-classes', action='store_true',
                        help='Usa todas as 80 classes do COCO na navegação (padrão: só classes internas)')
    parser.add_argument('--log-dir', type=str, default=None,
                        help='Pasta dos resultados (padrão: resultados/<data-hora>_yolo)')
    parser.add_argument('--sem-log', action='store_true', help='Não grava CSVs nem frames')
    parser.add_argument('--varredura', type=int, choices=[360, 180], default=360,
                        help='Sem saída: 360 = gira uma volta inteira (padrão); 180 = usa um gap '
                             'lembrado ou gira 90° para cada lado, e só gira 360° se não achar nada')
    parser.add_argument('--memoria-s', type=float, default=5.0,
                        help='Modo 180: idade máxima de um gap lembrado (s)')
    parser.add_argument('--memoria-m', type=float, default=0.5,
                        help='Modo 180: distância máxima entre o robô e onde o gap foi visto (m)')
    parser.add_argument('--perfil', choices=['altura', 'faixa'], default='altura',
                        help='altura = obstáculo pela altura do chão em toda a imagem (padrão); '
                             'faixa = método anterior, só a faixa do meio da imagem')
    parser.add_argument('--cam-altura', type=float, default=0.16,
                        help='Altura da câmera ao chão (m) no modo --perfil altura')
    parser.add_argument('--obst-h-min', type=float, default=0.04,
                        help='Abaixo desta altura (m) o ponto é chão')
    parser.add_argument('--obst-h-max', type=float, default=0.50,
                        help='Acima desta altura (m) o robô passa por baixo')
    parser.add_argument('--hz-anotada', type=float, default=10.0,
                        help='Taxa máxima de publicação de /yolo/annotated (Hz)')
    cli_args, ros_args = parser.parse_known_args(sys.argv[1:])

    log_dir = None
    if not cli_args.sem_log:
        raiz = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        log_dir = cli_args.log_dir or os.path.join(
            raiz, 'resultados', datetime.now().strftime('%Y%m%d_%H%M%S') + '_yolo')

    rclpy.init(args=ros_args)
    node = YoloDepthGap(
        model_name=cli_args.model,
        conf_thresh=cli_args.conf,
        show_gui=cli_args.gui,
        imgsz=cli_args.imgsz,
        fov_graus=cli_args.fov_graus,
        todas_classes=cli_args.todas_classes,
        log_dir=log_dir,
        hz_anotada=cli_args.hz_anotada,
        varredura=cli_args.varredura,
        memoria_s=cli_args.memoria_s,
        memoria_m=cli_args.memoria_m,
        perfil=cli_args.perfil,
        cam_altura=cli_args.cam_altura,
        obst_h_min=cli_args.obst_h_min,
        obst_h_max=cli_args.obst_h_max,
    )
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
