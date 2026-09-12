#!/usr/bin/env python3
"""Rotulador de caixas do dataset: desenha com o mouse, navega com o teclado.

As caixas ja vem pre-preenchidas por projecao da geometria conhecida, entao o
trabalho normal e **conferir e corrigir**, nao desenhar trinta caixas do zero.
Quem confere e uma pessoa: a projecao depende da pose registrada estar certa,
e uma caixa torta faria o avaliador perseguir um erro que nao existe.

Anotar "nao ha janela aqui" e tao util quanto anotar a caixa — e o unico jeito
de medir falso positivo.

    n / espaco  proximo          p  anterior
    arrastar    desenha a caixa  c  limpa a caixa (nao ha janela)
    b / r       classe azul / vermelha
    u           volta para a caixa projetada
    s           salva            q / ESC  salva e sai
"""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np

HELP = 'n/p navega  arrastar caixa  c limpa  b/r classe  u projetada  s salva  q sai'


def dominant(image, box, settings=((90, 135), (8, 170), 160)):
    """Cor que domina o interior da caixa, para conferir a classe anotada.

    Existe porque o erro que passa despercebido nao e a caixa torta, que se ve,
    e a **classe** trocada, que nao se ve: no dataset da barra, 9 de 22 caixas
    saíram marcadas como azuis com 93 a 100% de pixels vermelhos dentro, e o
    avaliador contou cada uma como falso positivo de uma barra que estava
    certa. Medir o que esta dentro da caixa custa nada e fecha esse buraco.
    """
    (blue_low, blue_high), (red_low, red_high), saturation = settings
    x0, y0, x1, y1 = [int(round(v)) for v in box]
    patch = cv2.cvtColor(image[y0:y1+1, x0:x1+1], cv2.COLOR_BGR2HSV).reshape(-1, 3)
    hue = patch[patch[:, 1] > saturation][:, 0]
    if hue.size == 0:
        return None
    red = float(((hue <= red_low) | (hue >= red_high)).mean())
    blue = float(((hue >= blue_low) & (hue <= blue_high)).mean())
    if max(red, blue) < .3:
        return None
    return 'red' if red > blue else 'blue'


class Labeller:
    def __init__(self, dataset):
        self.dataset = dataset
        self.labels = json.loads((dataset/'labels.json').read_text())
        frames = json.loads((dataset/'frames.json').read_text())
        self.frames = {f['frame']: f for f in frames}
        self.names = sorted(self.labels)
        self.index = 0
        self.drag = None
        self.dirty = False

    @property
    def name(self):
        return self.names[self.index]

    def entry(self):
        return self.labels.setdefault(self.name, {'class': None, 'box': None})

    def on_mouse(self, event, x, y, flags, _):
        if event == cv2.EVENT_LBUTTONDOWN:
            self.drag = [x, y, x, y]
        elif event == cv2.EVENT_MOUSEMOVE and self.drag is not None:
            self.drag[2:] = [x, y]
        elif event == cv2.EVENT_LBUTTONUP and self.drag is not None:
            x0, y0, x1, y1 = self.drag
            self.drag = None
            if abs(x1-x0) < 4 or abs(y1-y0) < 4:
                return
            entry = self.entry()
            entry['box'] = [float(min(x0, x1)), float(min(y0, y1)),
                            float(max(x0, x1)), float(max(y0, y1))]
            entry['class'] = entry.get('class') or 'blue'
            entry['source'] = 'manual'
            self.dirty = True

    def render(self):
        image = cv2.imread(str(self.dataset/f'{self.name}_left.png'))
        entry = self.labels.get(self.name, {})
        box = self.drag or entry.get('box')
        if box:
            manual = entry.get('source') == 'manual'
            colour = (0, 255, 0) if manual else (0, 200, 255)
            cv2.rectangle(image, (int(box[0]), int(box[1])),
                          (int(box[2]), int(box[3])), colour, 2)
        pose = self.frames.get(self.name, {})
        seen = dominant(image, box) if box else None
        alert = (seen is not None and entry.get('class') is not None
                 and seen != entry.get('class'))
        header = (f"{self.name} [{self.index+1}/{len(self.names)}]  "
                  f"d={pose.get('distance', '?')} lat={pose.get('lateral', '?')}  "
                  f"classe={entry.get('class')}  origem={entry.get('source', '-')}"
                  + (f'   !! dentro da caixa predomina {seen}' if alert else ''))
        banner = np.zeros((48, image.shape[1], 3), np.uint8)
        cv2.putText(banner, header, (6, 18), cv2.FONT_HERSHEY_SIMPLEX, .45,
                    (60, 60, 255) if alert else (255, 255, 255), 1)
        cv2.putText(banner, HELP, (6, 38), cv2.FONT_HERSHEY_SIMPLEX, .38, (160, 160, 160), 1)
        return np.vstack([banner, image])

    def save(self):
        (self.dataset/'labels.json').write_text(json.dumps(self.labels, indent=1)+'\n')
        self.dirty = False
        print('salvo:', self.dataset/'labels.json')

    def run(self):
        window = 'rotulador'
        cv2.namedWindow(window)
        cv2.setMouseCallback(window, self.on_mouse)
        while True:
            cv2.imshow(window, self.render())
            key = cv2.waitKey(30) & 0xFF
            if key in (ord('q'), 27):
                break
            if key in (ord('n'), ord(' ')):
                self.index = min(self.index+1, len(self.names)-1)
            elif key == ord('p'):
                self.index = max(self.index-1, 0)
            elif key == ord('c'):
                self.entry().update(box=None, **{'class': None}, source='manual')
                self.dirty = True
            elif key in (ord('b'), ord('r')):
                self.entry().update(**{'class': 'blue' if key == ord('b') else 'red'},
                                    source='manual')
                self.dirty = True
            elif key == ord('u'):
                projected = self.frames.get(self.name, {}).get('projected_box')
                self.entry().update(box=projected, source='projected',
                                    **{'class': 'blue' if projected else None})
                self.dirty = True
            elif key == ord('s'):
                self.save()
        cv2.destroyAllWindows()
        if self.dirty:
            self.save()


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--dataset', type=Path, required=True)
    args = parser.parse_args()
    for required in ('labels.json', 'frames.json'):
        if not (args.dataset/required).is_file():
            parser.error(f'{required} ausente em {args.dataset}')
    Labeller(args.dataset).run()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
