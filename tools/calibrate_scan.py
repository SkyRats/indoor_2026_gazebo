#!/usr/bin/env python3
"""Mede o /scan estereo (depth_scan.py, ADR 0020) contra a geometria real.

O LiDAR queimou; ninguem mediu ainda quanto o /scan derivado da profundidade
se parece com o que um LiDAR mediria. Esta ferramenta compara, em poses
CONHECIDAS de antemao, o /scan publicado contra o /scan que o ray-casting 2D
da cena inteira (perception/arena_raycast.py: `load_world` sobre o mundo do
proprio perfil, arena + hall ao redor) prediz para essa mesma pose — eco mais
proximo por setor, exatamente como depth_scan.py e safety/corridor.py
entendem a varredura.

Medido em 20260914 que a arena sozinha (sem o `indoor_hall` que envolve a
gaiola) sub-representa a cena: centenas de "eco falso"/"tendencia_distante"
por pose, todos a 4-10 m — exatamente nas paredes do hall, que a estereo
enxerga como qualquer outra superficie mas que o "esperado" antigo nao
conhecia. Onde a geometria ja estava completa (dentro do quadro de tubos) a
estereo casou 46 raios com 6 mm de rmse: o sensor estava certo, faltava
mundo.

Isto e bancada (AGENTS.md): teleporta o modelo pelo /set_entity_state, do
mesmo jeito que tools/capture_dataset.py. Um numero que justifique
comportamento de voo continua tendo de vir de voo — o que sai daqui e a
qualidade da varredura parada, nao um veredito sobre o comportamento que a
consome.

A pose e republicada durante `--settle` E durante a coleta das amostras, nao
so no settle: o modelo nao tem motor armado, a fisica do Gazebo o derruba em
menos de 1 s sem republicar, e a primeira versao desta ferramenta mediu
poses inteiras com o veiculo caido no chao sem avisar (z medido 0.042 m
contra o pedido; "eco falso" a 0.8 m que era so tapete e chao vistos de uma
camera a 10 cm de altura).

NUNCA rode isto numa pilha em que alguem esteja voando: teleporte muda a pose
do modelo por baixo do EKF (cuVSLAM/RTAB-Map), que nao tem como saber que nao
foi voo, e corrompe a odometria dali em diante. Sobe uma sessao propria
(`tools/imav sim --gui true` + perfil de percepcao) so para esta medicao.
"""
import argparse
import collections
import json
import math
import sys
import time
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import rclpy
from gazebo_msgs.srv import SetEntityState
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'src/imav_autonomy'))
sys.path.insert(0, str(ROOT/'src/imav_bringup'))
from imav_autonomy.perception.arena_raycast import (  # noqa: E402
    expected_scan, load_world, primitives_in_band, slice_at)
from imav_bringup.profiles import load  # noqa: E402

WORLDS_DIR = ROOT/'src/imav_sim/worlds'

#: O `set_entity_state` posiciona a ORIGEM DO MODELO; o base_link do iris
#: fica 91.38 mm acima dela (mesma constante de tools/capture_dataset.py —
#: sem isso a pose pedida e a pose medida discordam por essa distancia).
BASE_LINK_Z = .09138

#: Seis poses uteis, escolhidas pela geometria do arquivo real
#: (src/imav_sim/models/imav2026_arena/model.sdf), nao por tentativa. Cada
#: uma comenta de onde vem o alvo e a distancia.
DEFAULT_POSES = [
    # Janela azul: frame_blue_* centram o vao em x=1.48 y=-0.35 z=1.60.
    # 2.4 m e a distancia de aproximacao da missao; 1.2 m e quase no vao,
    # onde window_traverse decide o commit.
    (1.48-2.4, -0.35, 1.60, 0.0),
    (1.48-1.2, -0.35, 1.60, 0.0),
    # Barra vermelha: redbar em x=2.5 y=0 z=1.6 (cilindro deitado ao longo
    # de Y, raio 0.03). 1.3 m e a aproximacao; 0.8 m e perto, onde bar_cross
    # decide subir.
    (2.5-1.3, 0.0, 1.6, 0.0),
    (2.5-0.8, 0.0, 1.6, 0.0),
    # Barras azuis: bluebar_1/2 em x=3.5/4.5 y=0 z=0.80 -> primeira em x=3.5.
    # z=0.55 e a altura de aproximacao do bar_under, abaixo das barras
    # (0.80), antes de descer para passar por baixo. Distancia 1.0 m.
    (3.5-1.0, 0.0, 0.55, 0.0),
    # Corredor de tubos: tube_front_l/r em x=6.2, tube_back em x=7.2 ->
    # meio do corredor e x=6.7. Altura 1.5 m: acima do tubo horizontal
    # baixo (tube_h_low, z=0.461) e da travessa diagonal (tube_diag, pico
    # perto de z=1.42), abaixo do topo do quadro (2.0) — testa o scan
    # contra o poste de tras (tube_back) e a parte alta da diagonal.
    (6.7, 0.0, 1.5, 0.0),
]

#: Limiares de classificacao por raio (metros). 0.10 m de erro casado e
#: 0.20 m para eco falso/tendencia distante sao os numeros pedidos pela
#: bancada; a faixa entre 0.10 e 0.20 fica deliberadamente sem categoria —
#: nem certo nem claramente errado o bastante para contar como qualquer um
#: dos dois.
MATCH_TOLERANCE = 0.10
ECHO_TOLERANCE = 0.20
#: Faixas de distancia esperada para quebrar o erro casado por regime.
DISTANCE_BUCKETS = [(0.3, 1.0, '0.3-1'), (1.0, 2.0, '1-2'),
                    (2.0, 4.0, '2-4'), (4.0, math.inf, '>4')]


def parse_poses(text):
    """"x,y,z,yaw_deg;..." -> lista de dicts com yaw em radianos."""
    poses = []
    for chunk in text.split(';'):
        x, y, z, yaw_deg = (float(v) for v in chunk.split(','))
        poses.append({'x': x, 'y': y, 'z': z, 'yaw_deg': yaw_deg,
                      'yaw': math.radians(yaw_deg)})
    return poses


class Calibrate(Node):
    def __init__(self):
        super().__init__('calibrate_scan')
        self.scan = None
        self.client = self.create_client(SetEntityState, '/set_entity_state')
        self.request = None
        self.create_subscription(LaserScan, '/scan', self._on_scan, qos_profile_sensor_data)

    def _on_scan(self, msg):
        self.scan = msg

    def place(self, pose, seconds):
        """Teleporta e segura a pose, republicando — igual a capture_dataset.place().

        Republicar durante `seconds` (em vez de mandar uma vez) e o que
        segura a pose contra o passo de fisica do Gazebo nesse intervalo;
        so entao vale a pena esperar o /scan reagir a pose nova.
        """
        request = SetEntityState.Request()
        state = request.state
        state.name = 'iris_imav'
        state.reference_frame = 'world'
        state.pose.position.x, state.pose.position.y, state.pose.position.z = (
            float(pose['x']), float(pose['y']), float(pose['z']-BASE_LINK_Z))
        state.pose.orientation.z = math.sin(pose['yaw']/2)
        state.pose.orientation.w = math.cos(pose['yaw']/2)
        self.request = request
        end = time.monotonic()+seconds
        while time.monotonic() < end and rclpy.ok():
            self.client.call_async(request)
            rclpy.spin_once(self, timeout_sec=.02)

    def collect(self, count, timeout=20.):
        """`count` mensagens de /scan com carimbo distinto, mais recentes
        que a chamada — o que sobrou de antes da pose atual nao serve."""
        self.scan = None
        samples = []
        seen = set()
        end = time.monotonic()+timeout
        while len(samples) < count and time.monotonic() < end and rclpy.ok():
            # Segurar a pose tambem AQUI, nao so em place(): sem motor a
            # fisica derruba o modelo em menos de 1 s, e a primeira rodada
            # desta ferramenta mediu 6 poses com o veiculo no chao
            # (z=0.042 em vez de 0.76) — os "ecos falsos" a 0.8 m eram o
            # tapete e o chao vistos de uma camera a 10 cm de altura.
            self.client.call_async(self.request)
            rclpy.spin_once(self, timeout_sec=.05)
            msg = self.scan
            if msg is None:
                continue
            key = (msg.header.stamp.sec, msg.header.stamp.nanosec)
            if key in seen:
                continue
            seen.add(key)
            samples.append(msg)
        return samples


def median_scan(samples):
    """Mediana raio a raio; so serve se todas as amostras tem a mesma grade
    angular — a que a propria mensagem descreve nao muda entre mensagens do
    mesmo no com a mesma camera, mas checar e mais barato que assumir."""
    lengths = {len(s.ranges) for s in samples}
    if len(lengths) > 1:
        common = max(lengths, key=lambda n: sum(1 for s in samples if len(s.ranges) == n))
        samples = [s for s in samples if len(s.ranges) == common]
        print(f'  aviso: {len(lengths)-1} amostra(s) com grade angular diferente, descartada(s)')
    ranges = np.array([s.ranges for s in samples], dtype=np.float64)
    return np.median(ranges, axis=0), samples[0]


def classify(expected, measured):
    """Casado / eco falso / perdido / tendencia distante / borda casada.

    Borda casada (matched_edge) existe porque o esperado tambem discretiza:
    um poste de 3 cm cobre so ~2 graus, entao um raio bem na borda dele pode
    cair no setor vizinho vazio por causa de arredondamento de +-0.25 grau
    (visto ao vivo: raio a 31.4 graus lendo 1.49 m contra esperado=inf,
    porque o esperado daquele obstaculo termina em 30 graus). Isso e efeito
    de grade, nao eco inventado — e por isso sai de `false_echo` para uma
    categoria separada em vez de ficar escondido em `matched` ou inflando
    `false_echo` com um numero que a pessoa vai ler como "sensor mentindo".
    """
    # inf-inf da NaN com aviso; a diferenca so vale onde os dois sao finitos.
    both = np.isfinite(expected) & np.isfinite(measured)
    difference = np.where(both, measured-np.where(both, expected, 0.0), np.inf)
    matched = both & (np.abs(difference) <= MATCH_TOLERANCE)
    false_echo_raw = (np.isfinite(measured)
                      & (~np.isfinite(expected) | (measured < expected-ECHO_TOLERANCE)))
    missed = np.isfinite(expected) & ~np.isfinite(measured)
    far_bias = (np.isfinite(expected) & np.isfinite(measured)
               & (measured > expected+ECHO_TOLERANCE))

    # esperado do raio vizinho (+-1, i.e. +-angle_increment); sem vizinho nas
    # pontas da varredura, o que so pode perder um matched_edge legitimo la,
    # nunca criar um falso.
    expected_left = np.concatenate(([np.inf], expected[:-1]))
    expected_right = np.concatenate((expected[1:], [np.inf]))
    with np.errstate(invalid='ignore'):  # inf-inf nas pontas da varredura: sempre mascarado por isfinite
        edge_ok = ((np.isfinite(expected_left) & (np.abs(measured-expected_left) <= ECHO_TOLERANCE))
                  | (np.isfinite(expected_right) & (np.abs(measured-expected_right) <= ECHO_TOLERANCE)))
    matched_edge = false_echo_raw & edge_ok
    false_echo = false_echo_raw & ~edge_ok
    return matched, matched_edge, false_echo, missed, far_bias


def worst_false_echoes(angles, expected, measured, false_echo, top=3):
    """Os piores ecos falsos: mais perto do que deveria (esperado finito) ou
    mais perto do que faz sentido nada existir (esperado inf), o que for
    maior justifica pior — por isso a severidade muda de formula conforme
    o caso, mas a ordem final e sempre 'quanto mais grave, primeiro'."""
    indices = np.flatnonzero(false_echo)
    scored = []
    for i in indices:
        if np.isfinite(expected[i]):
            severity = float(expected[i]-measured[i])
            expected_m = float(expected[i])
        else:
            severity = -float(measured[i])  # sem esperado: quanto mais perto, mais grave
            expected_m = None
        scored.append((severity, i, expected_m))
    scored.sort(key=lambda item: item[0], reverse=True)
    return [{'angle_deg': math.degrees(angles[i]), 'expected_m': expected_m,
            'measured_m': float(measured[i])}
            for _, i, expected_m in scored[:top]]


def missed_rays(angles, expected, missed):
    """Todo raio perdido, com angulo e o que se esperava — sem top-N: e a
    lista inteira que mostra, por exemplo, que os "perdidos" de uma pose sao
    exatamente a faixa angular da barra vermelha e nao ruido espalhado."""
    return [{'angle_deg': float(math.degrees(angles[i])), 'expected_m': float(expected[i])}
            for i in np.flatnonzero(missed)]


def analyze_pose(measured, sample, world_primitives, envelope_height, pose):
    angle_min = sample.angle_min
    angle_increment = sample.angle_increment
    count = len(sample.ranges)
    range_min = sample.range_min
    range_max = sample.range_max
    angles = angle_min+np.arange(count)*angle_increment

    z_low = pose['z']-envelope_height/2
    z_high = pose['z']+envelope_height/2
    in_band = primitives_in_band(world_primitives, z_low, z_high)
    shapes = slice_at(world_primitives, z_low, z_high)
    expected = expected_scan(shapes, pose['x'], pose['y'], pose['yaw'],
                             angle_min, angle_increment, count, range_min, range_max)

    matched, matched_edge, false_echo, missed, far_bias = classify(expected, measured)
    error = measured[matched]-expected[matched]

    by_bucket = []
    for low, high, label in DISTANCE_BUCKETS:
        mask = matched & (expected >= low) & (expected < high)
        n = int(mask.sum())
        if n == 0:
            by_bucket.append({'range_m': label, 'n': 0, 'mean_error_m': None, 'rmse_m': None})
            continue
        bucket_error = measured[mask]-expected[mask]
        by_bucket.append({
            'range_m': label, 'n': n,
            'mean_error_m': float(np.mean(bucket_error)),
            'rmse_m': float(np.sqrt(np.mean(bucket_error**2))),
        })

    primitives_by_model = collections.Counter(p['model'] for p in in_band)

    result = {
        'pose': {'x': pose['x'], 'y': pose['y'], 'z': pose['z'], 'yaw_deg': pose['yaw_deg']},
        'rays_total': count,
        'coverage_deg': {'min': math.degrees(angle_min),
                         'max': math.degrees(angle_min+(count-1)*angle_increment)},
        'primitives_in_band': {
            'total': len(in_band),
            'by_model': dict(primitives_by_model),
        },
        'matched': {
            'count': int(matched.sum()),
            'mean_error_m': float(np.mean(error)) if error.size else None,
            'rmse_m': float(np.sqrt(np.mean(error**2))) if error.size else None,
            'p95_abs_error_m': float(np.percentile(np.abs(error), 95)) if error.size else None,
        },
        'matched_edge': {
            'count': int(matched_edge.sum()),
            'note': 'esperado finito so no raio vizinho (+-0.25 grau); efeito de '
                    'discretizacao na borda de um obstaculo fino, nao eco falso',
        },
        'false_echo': {
            'count': int(false_echo.sum()),
            'worst': worst_false_echoes(angles, expected, measured, false_echo),
        },
        'missed': {
            'count': int(missed.sum()),
            'rays': missed_rays(angles, expected, missed),
        },
        'far_bias': {'count': int(far_bias.sum())},
        'by_distance_bucket': by_bucket,
    }
    return result, angles, expected, matched, matched_edge, false_echo, missed


def plot_pose(path, angles, expected, measured, matched_edge, false_echo, missed, pose, index):
    fig, ax = plt.subplots(figsize=(6, 6))
    finite_e = np.isfinite(expected)
    ax.plot((expected[finite_e]*np.cos(angles[finite_e])),
           (expected[finite_e]*np.sin(angles[finite_e])),
           '.', color='0.6', markersize=3, label='esperado (mundo)')
    finite_m = np.isfinite(measured)
    ax.plot((measured[finite_m]*np.cos(angles[finite_m])),
           (measured[finite_m]*np.sin(angles[finite_m])),
           '.', color='tab:blue', markersize=3, label='medido (/scan)')
    if false_echo.any():
        ax.plot((measured[false_echo]*np.cos(angles[false_echo])),
               (measured[false_echo]*np.sin(angles[false_echo])),
               'o', color='tab:red', markersize=6, label='eco falso')
    if missed.any():
        ax.plot((expected[missed]*np.cos(angles[missed])),
               (expected[missed]*np.sin(angles[missed])),
               'o', color='tab:orange', markersize=6, label='perdido')
    if matched_edge.any():
        ax.plot((measured[matched_edge]*np.cos(angles[matched_edge])),
               (measured[matched_edge]*np.sin(angles[matched_edge])),
               'o', color='gold', markersize=5, label='borda casada (grade)')
    ax.plot(0, 0, 'k^', markersize=10)
    ax.set_xlabel('x do corpo (m, a frente)')
    ax.set_ylabel('y do corpo (m, esquerda)')
    ax.set_title(f"pose_{index:04d}  x={pose['x']:.2f} y={pose['y']:.2f} "
                f"z={pose['z']:.2f} yaw={pose['yaw_deg']:.0f} deg")
    ax.set_aspect('equal', adjustable='datalim')
    ax.grid(True, alpha=.3)
    ax.legend(loc='upper right', fontsize=8)
    fig.savefig(path, dpi=120)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--poses', type=str,
                        default=';'.join(f'{x:.3f},{y:.3f},{z:.3f},{yaw:.1f}'
                                         for x, y, z, yaw in DEFAULT_POSES),
                        help='"x,y,z,yaw_deg;..."; default: 6 poses da Missao 1 (ver DEFAULT_POSES)')
    parser.add_argument('--settle', type=float, default=2.0,
                        help='segundos segurando a pose antes de amostrar')
    parser.add_argument('--samples', type=int, default=20,
                        help='mensagens de /scan por pose, mediana raio a raio')
    parser.add_argument('--profile', default='sim_m1_perception',
                        help='de onde vem vehicle.envelope_height (faixa de altura do ray-casting)')
    args = parser.parse_args()

    poses = parse_poses(args.poses)
    args.out.mkdir(parents=True, exist_ok=True)

    profile = load(args.profile, ROOT/'src/imav_bringup/config')
    envelope_height = profile['vehicle']['envelope_height']
    # O mundo do PROPRIO perfil, nao um caminho fixo: sim_m1_perception
    # estende sim_cuvslam, que troca `launch.world` para imav2026_indoor.world
    # (arena + indoor_hall) — precision.world, o default do base.yaml, e um
    # cenario de bancada menor sem nenhum dos dois.
    world_path = WORLDS_DIR/profile['launch']['world']
    world_primitives = load_world(world_path)
    by_model = collections.Counter(p['model'] for p in world_primitives)
    print(f'mundo: {world_path.name}  primitivas: {dict(by_model)}')

    rclpy.init()
    node = Calibrate()
    if not node.client.wait_for_service(timeout_sec=15.):
        print('sem /set_entity_state: a simulacao esta no ar?')
        return 1

    results = []
    for index, pose in enumerate(poses):
        print(f'pose {index:04d}  x={pose["x"]:.2f} y={pose["y"]:.2f} '
             f'z={pose["z"]:.2f} yaw={pose["yaw_deg"]:.0f}', flush=True)
        node.place(pose, args.settle)
        samples = node.collect(args.samples)
        if not samples:
            print('  sem /scan: percepcao no ar? pulando esta pose')
            continue
        if len(samples) < args.samples:
            print(f'  aviso: so {len(samples)}/{args.samples} amostras de /scan')
        measured, reference = median_scan(samples)
        (result, angles, expected, matched, matched_edge, false_echo,
         missed) = analyze_pose(measured, reference, world_primitives, envelope_height, pose)
        result['samples_collected'] = len(samples)
        results.append(result)
        plot_pose(args.out/f'pose_{index:04d}.png', angles, expected, measured,
                  matched_edge, false_echo, missed, pose, index)
        m = result['matched']
        print(f"  primitivas na faixa={result['primitives_in_band']['total']} "
             f"{result['primitives_in_band']['by_model']}")
        print(f"  casados={result['matched']['count']}/{result['rays_total']}"
             + (f"  erro medio={m['mean_error_m']:+.3f} m  rmse={m['rmse_m']:.3f} m"
                if m['count'] else '  (nenhum raio casado)')
             + f"  borda_casada={result['matched_edge']['count']}"
               f"  eco_falso={result['false_echo']['count']}"
               f"  perdido={result['missed']['count']}"
               f"  tendencia_distante={result['far_bias']['count']}")

    (args.out/'calibration.json').write_text(json.dumps({
        'profile': args.profile, 'world': world_path.name,
        'world_primitives_by_model': dict(by_model),
        'envelope_height_m': envelope_height,
        'match_tolerance_m': MATCH_TOLERANCE, 'echo_tolerance_m': ECHO_TOLERANCE,
        'poses': results,
    }, indent=1)+'\n')

    print('\n' + '='*60)
    print(f'{len(results)}/{len(poses)} poses com /scan coletado; '
         f'detalhe em {args.out}/calibration.json e {args.out}/pose_NNNN.png')
    for index, result in enumerate(results):
        m = result['matched']
        print(f"  pose {index:04d}: casados={m['count']}/{result['rays_total']} "
             f"rmse={m['rmse_m']:.3f} m" if m['count'] else
             f"  pose {index:04d}: nenhum raio casado")
    return 0 if results else 2


if __name__ == '__main__':
    raise SystemExit(main())
