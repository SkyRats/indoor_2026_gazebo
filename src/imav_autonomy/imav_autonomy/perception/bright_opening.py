"""A janela vista de DENTRO da sala escura: o unico retangulo claro da imagem.
Modulo puro, sem rclpy.

Por fora o vao e um buraco escuro numa parede clara, com moldura colorida, e a
percepcao de passagens o acha. Por dentro nao ha moldura nem profundidade (a
parede e preta e sem textura); ha o contrario: o hall iluminado aparecendo pelo
vao. E o que basta para sair sem depender de odometria — que e justamente o que
se perde la dentro, porque o VIO nao tem o que rastrear no escuro.

`find_bright_openings(image_bgr, settings)` -> [{centre_px, width_px, height_px}]
dos retangulos claros inteiros no quadro, do maior para o menor.
"""
import cv2
import numpy as np


def find_bright_openings(image_bgr, settings):
    bright = (image_bgr.max(axis=2) >= settings['bright_value']).astype(np.uint8)
    bright = cv2.morphologyEx(bright, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
    count, _, stats, _ = cv2.connectedComponentsWithStats(bright, 8)
    height, width = bright.shape
    found = []
    for index in range(1, count):
        x, y, w, h, area = stats[index]
        if area < settings['min_area_px']:
            continue
        if x == 0 or y == 0 or x+w >= width or y+h >= height:
            continue                                # cortado pela borda: nao se sabe o meio
        if not 0.6 <= w/float(h) <= 2.4:
            continue                                # fresta ou faixa: o vao e ~1.2 : 1
        if area < settings['min_fill_ratio']*w*h:
            continue                                # nao e um retangulo cheio
        found.append({'centre_px': [float(x+w/2.0), float(y+h/2.0)],
                      'width_px': float(w), 'height_px': float(h)})
    return sorted(found, key=lambda o: -o['width_px']*o['height_px'])


def lateral_offset(opening, image_width, focal_px, opening_width_m):
    """(metros a ESQUERDA do eixo da camera em que esta o meio do vao, distancia
    ate ele) pelo tamanho aparente: o vao tem largura conhecida."""
    distance = focal_px*opening_width_m/opening['width_px']
    return -(opening['centre_px'][0]-(image_width-1)/2.0)*distance/focal_px, distance
