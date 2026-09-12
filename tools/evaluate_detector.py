#!/usr/bin/env python3
"""Roda o detector sobre o dataset anotado e diz, por quadro, o que houve.

Sem isto, "nao achou" e uma informacao so. Aqui cada quadro perdido vem com o
portao que o derrubou e o numero que causou a rejeicao, e cada quadro achado
vem com o erro contra a caixa anotada. E o laco que permite mexer num limiar e
saber em segundos se melhorou ou piorou — sem subir simulacao e sem voar.

Aceita sobreposicao de parametro na linha de comando para varrer um limiar
sem editar perfil: --set opening_evidence_ratio=0.15
"""
import argparse
import collections
import json
import sys
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'src/imav_autonomy'))
sys.path.insert(0, str(ROOT/'src/imav_bringup'))
from imav_autonomy.perception.bar_geometry import bars  # noqa: E402
from imav_autonomy.perception.opening_geometry import (  # noqa: E402
    classify_border, colour_masks, openings)
from imav_autonomy.perception.stereo_geometry import StereoDepth  # noqa: E402
from imav_bringup.profiles import load  # noqa: E402


def box_of(quad):
    quad = np.asarray(quad, dtype=float)
    return [float(quad[:, 0].min()), float(quad[:, 1].min()),
            float(quad[:, 0].max()), float(quad[:, 1].max())]


def overlap(a, b):
    """Intersecao sobre uniao entre duas caixas [x0, y0, x1, y1]."""
    x0, y0 = max(a[0], b[0]), max(a[1], b[1])
    x1, y1 = min(a[2], b[2]), min(a[3], b[3])
    if x1 <= x0 or y1 <= y0:
        return 0.0
    inter = (x1-x0)*(y1-y0)
    area = ((a[2]-a[0])*(a[3]-a[1]))+((b[2]-b[0])*(b[3]-b[1]))-inter
    return inter/area if area > 0 else 0.0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dataset', type=Path, required=True)
    parser.add_argument('--detector', choices=('openings', 'bars'), default='openings',
                        help='vao (ADR 0009) ou barra (ADR 0016)')
    parser.add_argument('--profile', default='sim_m1_perception')
    parser.add_argument('--iou', type=float, default=.3,
                        help='sobreposicao minima para contar como acerto')
    parser.add_argument('--set', action='append', default=[], metavar='CHAVE=VALOR')
    parser.add_argument('--verbose', action='store_true')
    args = parser.parse_args()

    cfg = dict(load(args.profile, ROOT/'src/imav_bringup/config')['perception'])
    for override in args.set:
        key, _, value = override.partition('=')
        if key not in cfg:
            parser.error(f'parametro desconhecido: {key}')
        cfg[key] = type(cfg[key])(float(value)) if isinstance(cfg[key], (int, float)) else value
        print(f'sobreposto: {key} = {cfg[key]}')
    info = json.loads((args.dataset/'camera_info.json').read_text())
    matrix = np.asarray(info['p'], dtype=float).reshape(3, 4)[:, :3].copy()
    labels = json.loads((args.dataset/'labels.json').read_text())
    # Depth recomputado do par, e nao gravado: assim os parametros do
    # StereoSGBM tambem entram na varredura, com `--set` ou trocando o perfil.
    stereo_cfg = load(args.profile, ROOT/'src/imav_bringup/config')['stereo_depth']
    engine = StereoDepth(stereo_cfg['disparities'], stereo_cfg['block_size'])

    hits = misses = false_positives = unlabelled = other_class = 0
    measured = []
    regime = {}
    gates = collections.Counter()
    errors = []
    for name in sorted(labels):
        bgr = cv2.imread(str(args.dataset/f'{name}_left.png'))
        right = cv2.imread(str(args.dataset/f'{name}_right.png'))
        depth, _ = engine.compute(cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY),
                                  cv2.cvtColor(right, cv2.COLOR_BGR2GRAY),
                                  info['p'], info['p_right'],
                                  cfg['min_depth'], cfg['max_depth'])
        trace = []
        masks = colour_masks(bgr, cfg)
        found = []
        if args.detector == 'bars':
            # Uma faixa por cor: a mais alta, que e a que o no publicaria.
            # Medir a melhor de dez seria medir um detector que nao existe.
            chosen = {}
            for bar in bars(depth, masks, matrix, cfg, trace=trace):
                chosen.setdefault(bar['class'], bar)
            found = [(bar['class'], list(bar['box']), bar)
                     for bar in chosen.values()]
        else:
            for opening in openings(depth, matrix, cfg, trace=trace):
                kind, _ = classify_border(opening, masks, cfg)
                if kind is None:
                    trace.append({'stage': 'border_colour_ratio'})
                    continue
                found.append((kind, box_of(opening['depth_quad']), opening))
        truth = labels[name]
        if truth.get('box') is None and truth.get('class') is None:
            unlabelled += 1
            if truth.get('class', 'x') is None and 'box' in truth:
                false_positives += len(found)
            if args.verbose or found:
                print(f'{name}  sem rotulo/sem janela  detectou {len(found)}')
            continue
        best = max((overlap(box, truth['box']), kind, box, extra)
                   for kind, box, extra in found) if found else (0.0, None, None, None)
        if best[0] >= args.iou:
            hits += 1
            regime.setdefault(name, True)
            centre = ((best[2][0]+best[2][2])/2, (best[2][1]+best[2][3])/2)
            wanted = ((truth['box'][0]+truth['box'][2])/2, (truth['box'][1]+truth['box'][3])/2)
            errors.append(float(np.hypot(centre[0]-wanted[0], centre[1]-wanted[1])))
            klass = '' if best[1] == truth.get('class') else f"  classe={best[1]}"
            extra = best[3] or {}
            metric = ''
            if args.detector == 'bars':
                span = f"{extra['range_m']:.2f} m" if extra.get('range_m') else 'sem alcance'
                topo = (f"  topo={extra['top_height_m']:+.3f} m"
                        if extra.get('top_height_m') is not None else '')
                metric = f"  d={span}{topo}  livre={extra['clearance_m']:.1f} m"
                measured.append((name, extra))
            if args.verbose:
                print(f'{name}  ACHOU iou={best[0]:.2f} erro={errors[-1]:5.1f} px{klass}{metric}')
        else:
            misses += 1
            regime.setdefault(name, False)
            reasons = collections.Counter(r['stage'] for r in trace)
            gates.update(reasons)
            detail = ', '.join(f'{k}x{v}' for k, v in reasons.most_common(3)) or 'nenhuma rejeicao'
            print(f'{name}  PERDEU  candidatos={len(found)}  portoes: {detail}')
        # Deteccao de outra classe nao e falso positivo do rotulo desta: o
        # dataset marca so a janela azul, e a vermelha existe no quadro.
        for kind, box, _ in found:
            if overlap(box, truth['box']) >= args.iou:
                continue
            if kind == truth.get('class'):
                false_positives += 1
                print(f'  {name} falso positivo {kind} em {[round(v) for v in box]}')
            else:
                other_class += 1

    total = hits+misses
    print('\n' + '='*60)
    print(f'quadros anotados com janela : {total}')
    print(f'  achou                     : {hits}' + (f' ({hits/total*100:.0f}%)' if total else ''))
    print(f'  perdeu                    : {misses}')
    print(f'falsos positivos            : {false_positives}')
    print(f'deteccoes de outra classe   : {other_class}  (a vermelha existe e nao esta rotulada)')
    print(f'quadros sem janela          : {unlabelled}')
    if errors:
        print(f'erro de centro (px)         : mediana {np.median(errors):.1f}  max {max(errors):.1f}')
    poses = {f['frame']: f for f in
             json.loads((args.dataset/'frames.json').read_text())}
    if regime and any('height' in p for p in poses.values()):
        # A altura da camera em relacao ao alvo separa dois regimes que nao
        # valem o mesmo. Aproximando-se, a camera esta na altura do alvo ou
        # abaixo dela, e e ai que a deteccao decide alguma coisa. Depois de
        # ter subido, o alvo ja foi passado. Uma taxa unica misturaria os dois.
        for label, keep in (('camera na altura do alvo ou abaixo',
                             lambda h: h <= 0),
                            ('camera acima do alvo', lambda h: h > 0)):
            rows = [ok for n, ok in regime.items()
                    if keep(poses[n].get('height', 0.0))]
            if rows:
                print(f'  {label:36s}: {sum(rows)}/{len(rows)} '
                      f'({100*sum(rows)/len(rows):.0f}%)')
    if measured:
        print('\nalcance e altura contra a verdade do asset '
              '(barra em x=4.00, topo em z=1.63):')
        print(f"  {'quadro':7s} {'d_real':>7s} {'d_medido':>9s} {'erro':>7s} "
              f"{'h_real':>7s} {'h_medida':>9s} {'erro':>7s}")
        for name, bar in measured:
            pose = poses[name]
            real_d = 4.00-(pose['x']+.0703)
            real_h = 1.63-(pose['z']+.00942)
            got_d = bar['range_m']
            got_h = bar['top_height_m']
            print(f"  {name:7s} {real_d:7.2f} "
                  + (f'{got_d:9.2f} {got_d-real_d:+7.2f} ' if got_d is not None
                     else f"{'-':>9s} {'-':>7s} ")
                  + f'{real_h:7.2f} '
                  + (f'{got_h:9.2f} {got_h-real_h:+7.2f}' if got_h is not None
                     else f"{'-':>9s} {'-':>7s}"))
    if gates:
        print('\nportoes que mais derrubaram:')
        for stage, count in gates.most_common():
            print(f'  {stage:26s} {count}')
    return 0 if total and hits == total and not false_positives else 1


if __name__ == '__main__':
    raise SystemExit(main())
