"""Bonecos ("bebes") da sala escura vistos de cima. Modulo puro, sem rclpy.

Esta e a INTERFACE do detector da Missao 2 com uma implementacao classica atras
dela (decisao da equipe, 20/set/2026): `detect_babies(image_bgr, px_per_m,
settings)` devolve `[{centre_px, skin_m2, extent_m}]`. Um detector treinado
(YOLO), quando houver fotos dos bonecos reais sob os LEDs, entra com a mesma
assinatura; quem conta (`room_inspect`) nao muda.

O classico: todos os bonecos do rulebook (Fig. 16) tem cabeca e membros cor de
pele a mostra, com qualquer roupa — e "their outfits may change".

1. mascara de pele em YCrCb (independe do brilho, que varia com o cone do LED),
   descartando o que o LED nao ilumina (`min_luma`);
2. abertura de `thin_m`: tira o que e fino demais para ser membro (frisos de
   madeira, que tem o mesmo tom);
3. dilatacao de `merge_m`: cabeca, bracos e pernas do MESMO boneco, separados
   pelo tronco vestido, viram um componente so;
4. cada componente cuja area de pele e cuja extensao cabem num boneco conta um.

Limite conhecido: madeira clara (OSB) tem tom de pele. Numa sala real forrada
de OSB e iluminada, isto precisa do detector treinado.
"""
import cv2
import numpy as np


def _kernel(metres, px_per_m):
    size = max(3, int(round(metres*px_per_m)) | 1)
    return cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (size, size))


def skin_mask(image_bgr, settings):
    ycrcb = cv2.cvtColor(image_bgr, cv2.COLOR_BGR2YCrCb)
    low = np.array([settings['min_luma'], settings['cr_min'], settings['cb_min']], np.uint8)
    high = np.array([255, settings['cr_max'], settings['cb_max']], np.uint8)
    return cv2.inRange(ycrcb, low, high)


def detect_babies(image_bgr, px_per_m, settings):
    """[{centre_px: [u, v], skin_m2, extent_m}] — um item por boneco visto."""
    if px_per_m <= 0:
        return []
    mask = cv2.morphologyEx(skin_mask(image_bgr, settings), cv2.MORPH_OPEN,
                            _kernel(settings['thin_m'], px_per_m))
    merged = cv2.dilate(mask, _kernel(2*settings['merge_m'], px_per_m))
    count, labels, stats, _ = cv2.connectedComponentsWithStats(merged, connectivity=8)
    found = []
    for label in range(1, count):
        skin = (labels == label) & (mask > 0)
        area = float(skin.sum())/(px_per_m*px_per_m)
        extent = (max(stats[label, cv2.CC_STAT_WIDTH], stats[label, cv2.CC_STAT_HEIGHT])/px_per_m
                  - 2*settings['merge_m'])
        if not (settings['min_skin_m2'] <= area <= settings['max_skin_m2']
                and extent <= settings['max_extent_m']):
            continue
        v, u = np.nonzero(skin)
        found.append({'centre_px': [float(u.mean()), float(v.mean())],
                      'skin_m2': area, 'extent_m': float(extent)})
    return found
