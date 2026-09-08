"""Coloca os pacotes do workspace no path sem exigir colcon build.

Os testes unitarios cobrem logica pura (contrato de proposta, frenagem, filtro
temporal, perfis). Nenhum deles sobe ROS, e por isso rodam em segundos e valem
como portao antes de qualquer coisa cara.
"""
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
for package in ('imav_autonomy', 'imav_bringup', 'imav_sim', 'imav_localization'):
    sys.path.insert(0, str(ROOT / 'src' / package))

CONFIG = ROOT / 'src' / 'imav_bringup' / 'config'
