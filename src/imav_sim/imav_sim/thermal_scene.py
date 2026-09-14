"""Geometria do backend radiometrico da camera termica simulada.

Este modulo pertence ao simulador: ele pode ler a verdade do mundo para
produzir uma medicao sintetica. A autonomia nunca importa este modulo e nunca
recebe nomes ou poses das caixas; recebe somente a imagem ``32FC1``.
"""
from dataclasses import dataclass
import math
import xml.etree.ElementTree as ET

import cv2
import numpy as np


# Montagem expressa no frame raiz do modelo iris_imav. O base_link incluido
# fica 0.09138 m acima dele; por isso z=0.05138 equivale a -0.04 no base_link.
CAMERA_TRANSLATION_MODEL = np.array([0.0094, 0.055, 0.05138])
CAMERA_RPY_MODEL = (-math.pi, 0.0, -math.pi / 2.0)
AMBIENT_CELSIUS = 24.0
CARDBOARD_CELSIUS = 27.0
HOT_CELSIUS = 65.0
NOISE_STD_CELSIUS = 0.15


@dataclass(frozen=True)
class ThermalBox:
    """Face superior retangular de uma caixa, no frame local da arena."""

    name: str
    centre: tuple
    size: tuple
    hot: bool

    def top_vertices(self):
        x, y, z = self.centre
        sx, sy, sz = self.size
        return np.array([
            [x-sx/2, y-sy/2, z+sz/2],
            [x+sx/2, y-sy/2, z+sz/2],
            [x+sx/2, y+sy/2, z+sz/2],
            [x-sx/2, y+sy/2, z+sz/2],
        ], dtype=np.float64)


def load_hotboxes(model_sdf):
    """Le as caixas do SDF; ``_hot`` e metadado privado do simulador."""
    root = ET.parse(model_sdf).getroot()
    boxes = []
    for visual in root.findall(".//visual"):
        name = visual.get('name', '')
        if not name.startswith('hotbox_'):
            continue
        pose = tuple(
            float(value) for value in visual.findtext('pose').split()[:3])
        size = tuple(float(value) for value in
                     visual.findtext('geometry/box/size').split())
        boxes.append(ThermalBox(
            name.replace('_hot', ''), pose, size, '_hot' in name))
    if len(boxes) != 3 or sum(box.hot for box in boxes) != 1:
        raise ValueError(
            'a arena precisa ter tres hotboxes e exatamente uma marcada _hot')
    return tuple(boxes)


def rpy_matrix(roll, pitch, yaw):
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def quaternion_matrix(quaternion):
    """Matriz que leva vetores do frame local ao mundo."""
    x, y, z, w = quaternion
    norm = x*x + y*y + z*z + w*w
    if norm <= 0:
        raise ValueError('quaternion nulo')
    scale = 2.0 / norm
    return np.array([
        [1-scale*(y*y+z*z), scale*(x*y-z*w), scale*(x*z+y*w)],
        [scale*(x*y+z*w), 1-scale*(x*x+z*z), scale*(y*z-x*w)],
        [scale*(x*z-y*w), scale*(y*z+x*w), 1-scale*(x*x+y*y)],
    ])


def intrinsics(width, height, horizontal_fov):
    focal = width / (2.0 * math.tan(horizontal_fov / 2.0))
    # Pixels quadrados; o FOV vertical decorre da razao de aspecto.
    return np.array([[focal, 0.0, (width-1)/2.0],
                     [0.0, focal, (height-1)/2.0],
                     [0.0, 0.0, 1.0]])


def render(boxes, vehicle_pose, arena_pose, width, height, horizontal_fov,
           rng=None):
    """Renderiza temperatura aparente vista pelo eixo optico inferior.

    ``vehicle_pose`` e ``arena_pose`` sao pares ``(xyz, quaternion xyzw)``.
    Retorna a imagem e o numero de faces de caixa que tocaram o quadro.
    """
    rng = rng or np.random.default_rng()
    image = rng.normal(AMBIENT_CELSIUS, NOISE_STD_CELSIUS,
                       (height, width)).astype(np.float32)
    vehicle_xyz, vehicle_q = vehicle_pose
    arena_xyz, arena_q = arena_pose
    r_world_vehicle = quaternion_matrix(vehicle_q)
    r_world_arena = quaternion_matrix(arena_q)
    r_vehicle_camera = rpy_matrix(*CAMERA_RPY_MODEL)
    r_world_camera = r_world_vehicle @ r_vehicle_camera
    camera_world = (np.asarray(vehicle_xyz)
                    + r_world_vehicle @ CAMERA_TRANSLATION_MODEL)
    k = intrinsics(width, height, horizontal_fov)
    visible = 0
    for box in boxes:
        world = np.asarray(arena_xyz) + box.top_vertices() @ r_world_arena.T
        camera = (world-camera_world) @ r_world_camera
        if np.any(camera[:, 2] <= 0.05):
            continue
        pixels = np.column_stack((
            k[0, 0]*camera[:, 0]/camera[:, 2] + k[0, 2],
            k[1, 1]*camera[:, 1]/camera[:, 2] + k[1, 2]))
        polygon = np.rint(pixels).astype(np.int32)
        if (polygon[:, 0].max() < 0 or polygon[:, 0].min() >= width
                or polygon[:, 1].max() < 0 or polygon[:, 1].min() >= height):
            continue
        temperature = HOT_CELSIUS if box.hot else CARDBOARD_CELSIUS
        cv2.fillConvexPoly(image, polygon, temperature)
        visible += 1
    return image, visible
