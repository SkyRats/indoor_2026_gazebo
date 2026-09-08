#!/usr/bin/env python3
"""Gera as texturas do hall que envolve a arena (models/indoor_hall).

Por que procedural em vez das texturas do Gazebo: bricks.png, paintedWall.jpg
e companhia sao *tileaveis*, e uma parede tilada e o pior caso pro SLAM visual
— todo trecho parece igual, o RTAB-Map fecha loop no lugar errado. Aqui cada
parede recebe uma imagem unica, sem repeticao, com paleta propria, de modo que
qualquer pedaco do hall identifica sozinho onde a camera esta.

Tres propriedades importam, e o gerador persegue as tres:
  1. nao-repeticao ao longo da parede  -> desambigua a posicao
  2. detalhe de alta frequencia em tudo -> alimenta ORB/GFTT do RTAB-Map
  3. paletas distintas entre paredes    -> desambigua a orientacao

Uso:  python3 scripts/make_hall_textures.py
Escreve em models/indoor_hall/materials/textures/.
"""

import pathlib

import numpy as np
from PIL import Image, ImageDraw

AQUI = pathlib.Path(__file__).resolve().parent
DEST = AQUI.parent / 'models' / 'indoor_hall' / 'materials' / 'textures'

# paleta por parede: (fundo, rodape, detalhe, acento)
PAREDES = {
    'wall_north': ((206, 202, 193), (92, 88, 82), (150, 146, 138), (176, 96, 60)),
    'wall_south': ((196, 201, 205), (78, 84, 90), (140, 148, 156), (60, 110, 150)),
    'wall_east':  ((205, 199, 186), (88, 80, 70), (152, 143, 128), (120, 140, 80)),
    'wall_west':  ((199, 196, 202), (82, 80, 88), (144, 140, 150), (140, 80, 130)),
}


def grao(w, h, rng, forca=7.0):
    """Ruido fino em todo o plano — sem isso a parede vira uma chapa lisa e o
    detector de features nao acha canto nenhum longe dos objetos."""
    fino = rng.normal(0, forca, (h, w, 1))
    # uma segunda escala, mais grossa, quebra a uniformidade do ruido branco
    gh, gw = max(2, h // 24), max(2, w // 24)
    grosso = rng.normal(0, forca * 1.6, (gh, gw, 1))
    grosso = np.asarray(
        Image.fromarray(
            np.clip(grosso[..., 0] + 128, 0, 255).astype(np.uint8)
        ).resize((w, h), Image.BICUBIC)
    ).astype(float)[..., None] - 128.0
    return fino + grosso


def poster(d, x, y, w, h, rng, acento):
    """Quadro/cartaz: moldura + conteudo abstrato de alto contraste."""
    d.rectangle([x, y, x + w, y + h], fill=(248, 246, 242), outline=(40, 38, 36), width=3)
    m = max(4, min(w, h) // 12)
    ix, iy, iw, ih = x + m, y + m, w - 2 * m, h - 2 * m
    estilo = rng.integers(0, 3)
    if estilo == 0:                                   # barras
        for i in range(int(rng.integers(3, 7))):
            bw = iw // 8
            bx = ix + int(rng.uniform(0, iw - bw))
            bh = int(rng.uniform(0.25, 0.9) * ih)
            d.rectangle([bx, iy + ih - bh, bx + bw, iy + ih],
                        fill=tuple(int(c) for c in rng.integers(30, 220, 3)))
    elif estilo == 1:                                 # circulos
        for _ in range(int(rng.integers(2, 5))):
            rr = int(rng.uniform(0.12, 0.32) * min(iw, ih))
            cxx = ix + int(rng.uniform(rr, max(rr + 1, iw - rr)))
            cyy = iy + int(rng.uniform(rr, max(rr + 1, ih - rr)))
            d.ellipse([cxx - rr, cyy - rr, cxx + rr, cyy + rr],
                      fill=tuple(int(c) for c in rng.integers(30, 220, 3)))
    else:                                             # bloco + linhas de texto
        d.rectangle([ix, iy, ix + iw, iy + ih // 2], fill=acento)
        for k in range(4):
            ly = iy + ih // 2 + 6 + k * max(3, ih // 14)
            if ly + 2 < iy + ih:
                d.line([ix + 4, ly, ix + int(iw * rng.uniform(0.4, 0.95)), ly],
                       fill=(70, 68, 66), width=2)


def janela(d, x, y, w, h, rng):
    d.rectangle([x, y, x + w, y + h], fill=(150, 176, 196), outline=(60, 62, 66), width=4)
    nc, nl = int(rng.integers(2, 5)), int(rng.integers(2, 4))
    for i in range(1, nc):
        d.line([x + i * w // nc, y, x + i * w // nc, y + h], fill=(60, 62, 66), width=3)
    for j in range(1, nl):
        d.line([x, y + j * h // nl, x + w, y + j * h // nl], fill=(60, 62, 66), width=3)
    # reflexo diagonal, mais canto pro detector
    d.line([x + 6, y + h - 6, x + w // 2, y + 6], fill=(205, 220, 232), width=5)


def porta(d, x, y, w, h, acento):
    d.rectangle([x, y, x + w, y + h], fill=(96, 88, 80), outline=(45, 42, 38), width=4)
    d.rectangle([x + w // 8, y + h // 10, x + 7 * w // 8, y + h // 2], outline=(60, 56, 50), width=3)
    d.ellipse([x + 7 * w // 8 - 10, y + h // 2 + 12, x + 7 * w // 8, y + h // 2 + 22], fill=acento)


def faz_parede(nome, w, h, cores, semente):
    fundo, rodape, detalhe, acento = cores
    rng = np.random.default_rng(semente)

    base = np.zeros((h, w, 3), float)
    base[:] = fundo
    # gradiente vertical: teto um pouco mais claro que a base
    base *= np.linspace(1.06, 0.90, h)[:, None, None]
    base += grao(w, h, rng)
    im = Image.fromarray(np.clip(base, 0, 255).astype(np.uint8))
    d = ImageDraw.Draw(im)

    hr = int(h * 0.11)                                  # rodape
    d.rectangle([0, h - hr, w, h], fill=rodape)
    d.line([0, h - hr, w, h - hr], fill=(30, 30, 30), width=3)
    ya = int(h * 0.22)                                  # friso horizontal
    d.rectangle([0, ya, w, ya + max(3, h // 60)], fill=detalhe)

    # elementos espalhados, sem periodicidade: passo sorteado a cada iteracao
    x = int(w * 0.02)
    while x < w - int(w * 0.06):
        tipo = rng.integers(0, 10)
        if tipo < 4:
            pw = int(rng.uniform(0.045, 0.10) * w)
            ph = int(rng.uniform(0.30, 0.55) * h)
            poster(d, x, int(rng.uniform(0.26, 0.42) * h), pw, ph, rng, acento)
            passo = pw
        elif tipo < 6:
            pw = int(rng.uniform(0.06, 0.11) * w)
            ph = int(rng.uniform(0.34, 0.46) * h)
            janela(d, x, int(h * 0.27), pw, ph, rng)
            passo = pw
        elif tipo < 7:
            pw = int(rng.uniform(0.035, 0.055) * w)
            ph = int(h * 0.60)
            porta(d, x, h - hr - ph, pw, ph, acento)
            passo = pw
        elif tipo < 8:                                   # pilastra
            pw = int(rng.uniform(0.012, 0.022) * w)
            d.rectangle([x, 0, x + pw, h - hr], fill=detalhe, outline=(60, 58, 54), width=2)
            passo = pw
        else:                                            # placa de sinalizacao
            pw = int(rng.uniform(0.03, 0.06) * w)
            ph = int(h * 0.10)
            yy = int(h * 0.26)
            d.rectangle([x, yy, x + pw, yy + ph], fill=acento, outline=(30, 30, 30), width=2)
            for k in range(3):
                ly = yy + 6 + k * (ph // 4)
                d.line([x + 5, ly, x + int(pw * rng.uniform(0.5, 0.9)), ly],
                       fill=(250, 250, 250), width=2)
            passo = pw
        x += passo + int(rng.uniform(0.015, 0.075) * w)

    return im


def faz_teto(w, h, semente):
    rng = np.random.default_rng(semente)
    a = np.zeros((h, w, 3), float)
    a[:] = (198, 198, 200)
    a += grao(w, h, rng, 5.0)
    im = Image.fromarray(np.clip(a, 0, 255).astype(np.uint8))
    d = ImageDraw.Draw(im)
    nc, nl = 24, 14
    for i in range(nc + 1):
        d.line([i * w // nc, 0, i * w // nc, h], fill=(168, 168, 172), width=2)
    for j in range(nl + 1):
        d.line([0, j * h // nl, w, j * h // nl], fill=(168, 168, 172), width=2)
    # luminarias, em posicoes irregulares pra nao virar padrao periodico
    for _ in range(26):
        i, j = int(rng.integers(0, nc)), int(rng.integers(0, nl))
        x0, y0 = i * w // nc + 4, j * h // nl + 4
        d.rectangle([x0, y0, x0 + w // nc - 8, y0 + h // nl - 8], fill=(246, 244, 232))
    return im


def faz_piso(w, h, semente):
    rng = np.random.default_rng(semente)
    a = np.zeros((h, w, 3), float)
    a[:] = (150, 148, 144)
    a += grao(w, h, rng, 9.0)
    im = Image.fromarray(np.clip(a, 0, 255).astype(np.uint8))
    d = ImageDraw.Draw(im)
    lado = w // 32
    for i in range(0, w, lado):
        d.line([i, 0, i, h], fill=(126, 124, 121), width=2)
    for j in range(0, h, lado):
        d.line([0, j, w, j], fill=(126, 124, 121), width=2)
    # manchas largas: dao textura de baixa frequencia pro piso nao ficar chapado
    for _ in range(45):
        rr = int(rng.uniform(lado * 0.6, lado * 3.0))
        cxx, cyy = int(rng.uniform(0, w)), int(rng.uniform(0, h))
        t = int(rng.integers(-12, 12))
        d.ellipse([cxx - rr, cyy - rr // 2, cxx + rr, cyy + rr // 2],
                  fill=(150 + t, 148 + t, 144 + t))
    return im


def salva(im, nome):
    # JPEG e nao PNG: o grao fino nao comprime em PNG e as seis texturas
    # passariam de 5 MB no repo; em q=92 sem subamostragem de croma ficam em
    # 1.6 MB e o ruido que interessa ao detector de features sobrevive.
    caminho = DEST / f'{nome}.jpg'
    im.convert('RGB').save(caminho, quality=92, subsampling=0, optimize=True)
    print(f'  {caminho.name:20s} {im.size}  {caminho.stat().st_size // 1024} KB')


def main():
    DEST.mkdir(parents=True, exist_ok=True)
    # paredes longas 24 x 5.5 m; curtas 15 x 5.5 m — resolucao segue a proporcao
    tam = {'wall_north': (2048, 469), 'wall_south': (2048, 469),
           'wall_east': (1280, 469), 'wall_west': (1280, 469)}
    for k, (nome, cores) in enumerate(PAREDES.items()):
        w, h = tam[nome]
        im = faz_parede(nome, w, h, cores, semente=1000 + k)
        salva(im, nome)

    salva(faz_teto(1536, 960, 77), 'hall_ceiling')
    salva(faz_piso(1536, 960, 99), 'hall_floor')


if __name__ == '__main__':
    main()
