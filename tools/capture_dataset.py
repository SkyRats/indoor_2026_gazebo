#!/usr/bin/env python3
"""Posiciona o drone em varias poses e salva os pares estereo, para anotacao.

Existe porque iterar no detector pela simulacao e caro e cego: cada tentativa
custa subir a pilha, voar e ler um relatorio, e quando falha nao se sabe qual
dos dez portoes derrubou o quadro. Com os pares em disco e a caixa anotada por
uma pessoa, o laco vira segundos e o resultado vira numero.

Salva **esquerda e direita**, e nao o depth: assim o StereoSGBM tambem pode ser
reavaliado offline, e a captura nao depende da pilha de percepcao estar no ar.

Teleporte aqui e legitimo — isto e bancada de dados, nao validacao de voo. Um
numero que justifique comportamento de voo continua tendo de vir de voo.
"""
import argparse
import json
import math
import time
from pathlib import Path

import cv2
import rclpy
from cv_bridge import CvBridge
from gazebo_msgs.srv import SetEntityState
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

#: Alvos conhecidos da arena: centro para gerar poses, e a caixa em coordenadas
#: do mundo que e projetada para pre-preencher o rotulo.
TARGETS = {
    'janela_azul': {'centre': (1.48, -0.35, 1.60), 'class': 'blue',
                    'box': (1.50, -0.65, 1.35, 1.50, -0.05, 1.85)},
    # Cilindro de r=0.03 em x=2.5, z=1.6, ao longo de Y entre os postes.
    'barra_vermelha': {'centre': (2.50, 0.00, 1.60), 'class': 'red',
                       'box': (2.47, -0.75, 1.57, 2.53, 0.75, 1.63)},
    # As duas azuis (r=0.025, z=0.80) em quadros proprios, 1.0 m uma da outra
    # (desenho da arena de 14/set/2026): de frente a segunda aparece atras da
    # primeira, 1 m mais fundo — o detector nao pode fundi-las numa so.
    'barra_azul_1': {'centre': (3.50, 0.00, 0.80), 'class': 'blue',
                     'box': (3.475, -0.75, 0.775, 3.525, 0.75, 0.825)},
    'barra_azul_2': {'centre': (4.50, 0.00, 0.80), 'class': 'blue',
                     'box': (4.475, -0.75, 0.775, 4.525, 0.75, 0.825)},
    # Quadro de tubos do V4 (Fig. 13b): o plano frontal, x=6.2, 0.75 x 2.0 m;
    # o poste de tras (x=7.2) fica fora da caixa de proposito — e o que o
    # detector NAO deve fundir com o plano da frente.
    'tubos': {'centre': (6.20, 0.00, 1.00), 'class': 'red',
              'box': (6.15, -0.425, 0.00, 6.25, 0.425, 2.00)},
    # A travessa do quadro (tubo de 0.10 m a 0.461 m): e a "barra vermelha"
    # que o tube_pass passa por cima. Baixa, com o piso logo atras dela em
    # profundidade — o caso que os portoes de fundo do detector nao previram.
    'travessa_tubos': {'centre': (6.20, 0.00, 0.461), 'class': 'red',
                       'box': (6.15, -0.375, 0.411, 6.25, 0.375, 0.511)},
}
#: Grades de poses. `padrao` e a grade pequena original (uma pessoa confere
#: cada caixa); `desafiador` cobre o que derrubou o voo: muito perto (0.5 m),
#: camera acima e abaixo da barra (a azul e vista de cima na altura de
#: cruzeiro, a vermelha de baixo depois da janela), fora do eixo e guinado.
PRESETS = {
    'padrao': {'distances': [0.8, 1.1, 1.5, 2.0, 2.6], 'laterals': [-0.2, 0.0, 0.2],
               'heights': [0.0], 'yaws': [0.0]},
    'desafiador': {'distances': [0.5, 0.8, 1.2, 1.8], 'laterals': [-0.3, 0.0, 0.3],
                   'heights': [-0.4, 0.0, 0.4], 'yaws': [0.0, 12.0]},
}
WINDOW = TARGETS['janela_azul']['centre']
CAMERA_FORWARD = .0703
def corners(box):
    """Oito cantos da caixa do alvo; projetar todos cobre cilindro e painel."""
    x0, y0, z0, x1, y1, z1 = box
    return [(x, y, z) for x in (x0, x1) for y in (y0, y1) for z in (z0, z1)]
#: Lente esquerda no corpo: 70.3 mm a frente, 31.5 mm para a esquerda.
LENS = (.0703, .0315, .00942)
#: O `set_entity_state` posiciona a ORIGEM DO MODELO, e o base_link do iris
#: incluido fica 91.38 mm acima dela. Mandar z=1.60 punha a camera em 1.70 e
#: a projecao, que assumia 1.61, desenhava a caixa alta — 32 px a 0.9 m.
BASE_LINK_Z = .09138


def project(pose, matrix, shape, box):
    """Caixa do vao na imagem esquerda, ou None se nao estiver visivel.

    Serve para **pre-preencher** a anotacao, nao para substitui-la: quem
    confere e uma pessoa. Sem isto cada quadro exigiria digitar quatro
    numeros do zero, e ninguem anota trinta quadros assim.
    """
    height, width = shape
    cos, sin = math.cos(pose['yaw']), math.sin(pose['yaw'])
    pixels = []
    for wx, wy, wz in corners(box):
        dx, dy, dz = wx-pose['x'], wy-pose['y'], wz-pose['z']
        bx = dx*cos+dy*sin-LENS[0]
        by = -dx*sin+dy*cos-LENS[1]
        bz = dz-LENS[2]
        if bx <= .05:
            return None
        pixels.append((matrix[0][0]*(-by)/bx+matrix[0][2],
                       matrix[1][1]*(-bz)/bx+matrix[1][2]))
    xs = [p[0] for p in pixels]
    ys = [p[1] for p in pixels]
    box = [min(xs), min(ys), max(xs), max(ys)]
    if box[2] < 0 or box[0] > width or box[3] < 0 or box[1] > height:
        return None
    return [round(v, 1) for v in box]


def poses(distances, laterals, heights, yaws, centre):
    """Grade deterministica de poses do base_link, olhando para o alvo."""
    for distance in distances:
        for lateral in laterals:
            for height in heights:
                for yaw in yaws:
                    yield {'x': centre[0]-distance-CAMERA_FORWARD,
                           'y': centre[1]+lateral, 'z': centre[2]+height,
                           'yaw': math.radians(yaw), 'distance': distance,
                           'lateral': lateral, 'height': height, 'yaw_deg': yaw}


class Capture(Node):
    def __init__(self):
        super().__init__('capture_dataset')
        self.bridge = CvBridge()
        self.latest = {}
        self.info = None
        for side in ('left', 'right'):
            self.create_subscription(
                Image, f'/zed_mini/{side}/image_raw',
                lambda msg, key=side: self.latest.__setitem__(key, msg),
                qos_profile_sensor_data)
        self.info_right = None
        self.create_subscription(CameraInfo, '/zed_mini/left/camera_info',
                                 lambda msg: setattr(self, 'info', msg),
                                 qos_profile_sensor_data)
        self.create_subscription(CameraInfo, '/zed_mini/right/camera_info',
                                 lambda msg: setattr(self, 'info_right', msg),
                                 qos_profile_sensor_data)
        self.client = self.create_client(SetEntityState, '/set_entity_state')

    def ready(self):
        return (self.info is not None and self.info_right is not None
                and set(self.latest) == {'left', 'right'})

    def place(self, pose, seconds):
        request = SetEntityState.Request()
        state = request.state
        state.name = 'iris_imav'
        state.reference_frame = 'world'
        # `pose['z']` e a altura desejada do base_link; o servico quer a
        # origem do modelo, que fica BASE_LINK_Z abaixo dele.
        state.pose.position.x, state.pose.position.y, state.pose.position.z = (
            float(pose['x']), float(pose['y']), float(pose['z']-BASE_LINK_Z))
        state.pose.orientation.z = math.sin(pose['yaw']/2)
        state.pose.orientation.w = math.cos(pose['yaw']/2)
        end = time.monotonic()+seconds
        while time.monotonic() < end and rclpy.ok():
            self.client.call_async(request)
            rclpy.spin_once(self, timeout_sec=.02)

    def pair(self, timeout=3.):
        """Par com o mesmo carimbo; quadros de instantes diferentes nao servem."""
        end = time.monotonic()+timeout
        while time.monotonic() < end and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=.05)
            stamps = {k: (m.header.stamp.sec, m.header.stamp.nanosec)
                      for k, m in self.latest.items()}
            if len(stamps) == 2 and len(set(stamps.values())) == 1:
                return (self.bridge.imgmsg_to_cv2(self.latest['left'], 'bgr8'),
                        self.bridge.imgmsg_to_cv2(self.latest['right'], 'bgr8'),
                        stamps['left'])
        return None


def numbers(text):
    return [float(v) for v in text.split(',')]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--target', choices=sorted(TARGETS), default='janela_azul')
    # Grade pequena de proposito: alguem tem de conferir cada caixa.
    parser.add_argument('--preset', choices=sorted(PRESETS), default='padrao',
                        help='grade de poses; --distances/--laterals/--heights/--yaws sobrepoem')
    parser.add_argument('--distances', type=numbers, default=None)
    parser.add_argument('--laterals', type=numbers, default=None)
    parser.add_argument('--heights', type=numbers, default=None)
    parser.add_argument('--yaws', type=numbers, default=None)
    parser.add_argument('--settle', type=float, default=1.2,
                        help='segundos segurando a pose antes de capturar')
    args = parser.parse_args()
    for key, value in PRESETS[args.preset].items():
        if getattr(args, key) is None:
            setattr(args, key, list(value))
    args.out.mkdir(parents=True, exist_ok=True)

    rclpy.init()
    node = Capture()
    if not node.client.wait_for_service(timeout_sec=15.):
        print('sem /set_entity_state: a simulacao esta no ar?')
        return 1
    deadline = time.monotonic()+60.
    while rclpy.ok() and not node.ready() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.1)
    if not node.ready():
        print('faltou imagem ou camera_info')
        return 1

    # As duas P sao necessarias para recomputar o depth offline: a baseline
    # sai da diferenca entre elas, e sem isso o dataset so serviria ao detector.
    (args.out/'camera_info.json').write_text(json.dumps({
        'p': list(node.info.p), 'k': list(node.info.k),
        'p_right': list(node.info_right.p),
        'width': node.info.width, 'height': node.info.height}, indent=1)+'\n')

    target = TARGETS[args.target]
    plan = list(poses(args.distances, args.laterals, args.heights, args.yaws,
                      target['centre']))
    records = []
    for index, pose in enumerate(plan):
        node.place(pose, args.settle)
        frame = node.pair()
        if frame is None:
            print(f'{index:04d}  sem par sincronizado; pulando')
            continue
        name = f'{index:04d}'
        cv2.imwrite(str(args.out/f'{name}_left.png'), frame[0])
        cv2.imwrite(str(args.out/f'{name}_right.png'), frame[1])
        box = project(pose, [list(node.info.p[0:4]), list(node.info.p[4:8])],
                      frame[0].shape[:2], target['box'])
        records.append({'frame': name, 'stamp': frame[2], 'projected_box': box,
                        **{k: pose[k] for k in
                           ('x', 'y', 'z', 'distance', 'lateral', 'height', 'yaw_deg')}})
        print(f"{name}  d={pose['distance']:.1f} lat={pose['lateral']:+.2f} "
              f"h={pose['height']:+.2f} yaw={pose['yaw_deg']:+.0f}", flush=True)

    (args.out/'frames.json').write_text(json.dumps(records, indent=1)+'\n')
    labels = args.out/'labels.json'
    if not labels.exists():
        # Esqueleto para anotar a mao. `box` e [x0, y0, x1, y1] em pixels da
        # imagem esquerda. `class: null` com `box: null` significa "nao ha
        # janela neste quadro", anotacao tao util quanto a outra: mede falso
        # positivo.
        labels.write_text(json.dumps(
            {r['frame']: {'class': (target['class'] if r['projected_box'] else None),
                          'box': r['projected_box'], 'source': 'projected'}
             for r in records}, indent=1)+'\n')
        print('\ncaixas pre-preenchidas por projecao em', labels)
        print('confira e corrija; troque "source" para "manual" no que ajustar')
    print(f'dataset: {args.out}  ({len(records)} de {len(plan)} poses)')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
