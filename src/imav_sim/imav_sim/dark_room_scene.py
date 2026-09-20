"""Escuridao da sala escura e o LED do drone, aplicados a imagem da camera
inferior. Modulo puro (numpy), sem ROS.

O Gazebo Classic nao faz sombra de luz pontual nem barra a luz ambiente: dentro
da sala os objetos saem renderizados como se estivessem no hall. O forro escuro
do modelo engana o olho, nao a camera. Aqui a imagem renderizada e tratada como
REFLETANCIA da cena, e a iluminacao e refeita:

* fora da sala: a imagem passa como veio;
* dentro, LED apagado: `dark_gain` de luz ambiente residual (a que entra pelas
  janelas) mais ruido do sensor — quase preto;
* dentro, LED aceso: cada pixel recebe o feixe do LED, que aponta para baixo com
  a camera: cai com cos^n do angulo ao eixo (n do meio-angulo do feixe) e com o
  quadrado da distancia, normalizado em `reference_height`.

A distancia usa o plano do piso visto de `height_m`; objetos sobre camas ficam
um pouco mais perto e sairiam um pouco mais claros — efeito ignorado.
"""
import json
import math
from pathlib import Path

import numpy as np


def load_room(arena_model_path):
    """Limites internos da sala (mundo) do `babies.json` ao lado do SDF gerado;
    None se a arena nao tem sala com bonecos (mundos de bancada)."""
    path = Path(arena_model_path).parent/'babies.json'
    if not path.is_file():
        return None
    room = json.loads(path.read_text()).get('room')
    return None if room is None else tuple(float(room[k]) for k in ('xmin', 'xmax', 'ymin', 'ymax'))


def inside(room, x, y):
    return room is not None and room[0] <= x <= room[1] and room[2] <= y <= room[3]


def beam_exponent(half_angle_deg):
    """n tal que cos^n(meio-angulo) = 0.5: a definicao usual de feixe de LED."""
    return math.log(0.5)/math.log(math.cos(math.radians(half_angle_deg)))


def beam(width, height, focal_px, height_m, reference_height, half_angle_deg):
    """Ganho de iluminacao por pixel (HxW), 1.0 no eixo a `reference_height`."""
    u = np.arange(width)-(width-1)/2.0
    v = np.arange(height)-(height-1)/2.0
    tangent2 = (u[None, :]**2+v[:, None]**2)/(focal_px*focal_px)
    cosine = 1.0/np.sqrt(1.0+tangent2)
    # distancia ao piso ao longo do raio = height/cos; intensidade ~ cos^n / d^2
    falloff = cosine**beam_exponent(half_angle_deg)
    return falloff*(cosine*reference_height/max(height_m, 0.05))**2


def relight(image, is_inside, light_on, focal_px, height_m, settings, rng):
    """`image` uint8 HxWx3 -> uint8 HxWx3."""
    if not is_inside:
        return image
    pixels = image.astype(np.float32)
    gain = np.full(image.shape[:2], settings['dark_gain'], np.float32)
    if light_on:
        gain = gain+settings['led_gain']*beam(
            image.shape[1], image.shape[0], focal_px, height_m,
            settings['reference_height'], settings['beam_half_angle_deg']).astype(np.float32)
    lit = pixels*gain[:, :, None]+rng.normal(0.0, settings['noise_sigma'], image.shape)
    return np.clip(lit, 0, 255).astype(np.uint8)
