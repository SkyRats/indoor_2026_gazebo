"""Deteccao de marcadores ArUco 5x5 numa imagem. Modulo puro, sem rclpy.

O rulebook usa marcadores 5x5 (id 0 na decolagem, id 1 na plataforma de
pouso); a arena do V5 tem ainda os ids 2 e 3 no fim das passagens laterais.
A API do OpenCV mudou na 4.7: as duas sao aceitas, como em
`outdoor_2026/shared/navigation/precision_landing.py`, de onde veio a ideia.
"""
import cv2
import numpy as np

DICTIONARY = cv2.aruco.DICT_5X5_250

#: Os marcadores da arena tem so 10% de margem branca (0.64 de um modulo). No
#: piso cinza, o quadrado branco da margem e o quadrado preto do marcador viram
#: dois candidatos quase coincidentes, e com o padrao (0.05) o detector
#: descarta o de DENTRO — o marcador — como duplicata do de fora. Medido em
#: 19/set/2026 sobre a textura da arena: 0 de 6 deteccoes com 0.05, 6 de 6
#: com 0.02.
MIN_MARKER_DISTANCE_RATE = 0.02

if hasattr(cv2.aruco, 'ArucoDetector'):
    _PARAMS = cv2.aruco.DetectorParameters()
    _PARAMS.minMarkerDistanceRate = MIN_MARKER_DISTANCE_RATE
    _DETECTOR = cv2.aruco.ArucoDetector(
        cv2.aruco.getPredefinedDictionary(DICTIONARY), _PARAMS)

    def _detect(grey):
        return _DETECTOR.detectMarkers(grey)
else:
    _DICT = cv2.aruco.Dictionary_get(DICTIONARY)
    _PARAMS = cv2.aruco.DetectorParameters_create()
    _PARAMS.minMarkerDistanceRate = MIN_MARKER_DISTANCE_RATE

    def _detect(grey):
        return cv2.aruco.detectMarkers(grey, _DICT, parameters=_PARAMS)


def detect_markers(image):
    """[{id, centre_px: [u, v], side_px, corners_px}] de cada marcador inteiro no
    quadro. Os cantos vem na ordem do marcador (nao da imagem): o par de bordas
    0/2 e o par 1/3 sao sempre os mesmos lados do marcador fisico."""
    grey = image if image.ndim == 2 else cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    corners, ids, _ = _detect(grey)
    if ids is None:
        return []
    found = []
    for corner, marker_id in zip(corners, ids.flatten()):
        points = corner.reshape(4, 2)
        sides = [float(np.linalg.norm(points[i]-points[(i+1) % 4])) for i in range(4)]
        centre = points.mean(axis=0)
        found.append({'id': int(marker_id), 'centre_px': [float(centre[0]), float(centre[1])],
                      'side_px': float(np.mean(sides)),
                      'corners_px': [[float(u), float(v)] for u, v in points]})
    return found
