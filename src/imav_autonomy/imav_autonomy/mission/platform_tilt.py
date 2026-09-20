"""Fase do pitch da plataforma de pouso, medida pela camera. Modulo puro.

No modo 2 do rulebook o prato translada E arfa +-15 graus. O toque e uma queda
curta com motor cortado: sobre o prato inclinado o veiculo bate com uma perna
so, quica e capota (run 20260920T072246: rastreio a 1 cm do centro, prato a
-9 graus, roll de 128 graus depois do toque). Nivelado, e o mesmo toque do
modo 1. Entao o toque tem hora: quando o prato passa pelo nivel.

**Medida.** Vista de cima, a borda do marcador que o pitch levanta fica mais
perto da camera e aparece MAIOR que a oposta, que desce. Para bordas opostas a
+-`s` do eixo (s = meio lado) e camera a `h` do centro:

    L_perto / L_longe = (h + s.sin(t)) / (h - s.sin(t))
    sin(t) = (h / s) . (L_perto - L_longe) / (L_perto + L_longe)

A 1,3 m, 15 graus sao 15 % de diferenca entre as duas bordas — dez vezes o
ruido dos cantos. O encurtamento (cos t = 0,97) nao serve: nao tem sinal e e
fraco. Os dois pares de bordas sao medidos; o eixo do pitch e fixo no prato, e
vale o par que oscila.

**Fase.** Cruzamentos por zero do seno filtrado, descontado o atraso do filtro;
o meio periodo sai dos intervalos entre eles (o rulebook nao fixa o periodo, por
isso e medido). Buracos na deteccao nao sao interpolados, e um intervalo que
engoliu um cruzamento conta como dois meios periodos. Sem dois cruzamentos nao
ha previsao.
"""
import math

#: Janela de amostras (s). Dois periodos de 8 s.
WINDOW_S = 16.0
#: Filtro exponencial do seno, por amostra (~15 Hz): tira o ruido dos cantos
#: sem atrasar mais que ~0,1 s um sinal de 0,125 Hz.
ALPHA = 0.35
#: Cruzamentos mais proximos que isto sao o mesmo, repicado pelo ruido.
SAME_CROSSING_S = 1.0
#: Buraco entre amostras acima do qual nao se interpola nada: parado sobre o
#: curso (emboscada) o marcador sai do quadro nas pontas por segundos, e uma
#: reta atraves de um pedaco de senoide poe o cruzamento no lugar errado.
GAP_S = 0.5


def tilt_sines(corners_px, height_m, marker_size_m):
    """(seno do pitch pelo par de bordas 0/2, pelo par 1/3) de um marcador
    quadrado; None se a geometria nao serve."""
    if corners_px is None or len(corners_px) != 4 or not height_m or height_m <= 0:
        return None
    sides = [math.dist(corners_px[i], corners_px[(i+1) % 4]) for i in range(4)]
    if min(sides) <= 0:
        return None
    scale = height_m/(marker_size_m/2.0)
    return (scale*(sides[0]-sides[2])/(sides[0]+sides[2]),
            scale*(sides[1]-sides[3])/(sides[1]+sides[3]))


class TiltPhase:
    def __init__(self):
        self.samples = []           # (stamp, seno filtrado par 0/2, par 1/3)

    def add(self, stamp, sines):
        if sines is None or not all(math.isfinite(v) for v in sines):
            return
        if self.samples and stamp <= self.samples[-1][0]:
            return
        if self.samples and stamp-self.samples[-1][0] <= GAP_S:
            _, a, b = self.samples[-1]
            sines = (a+ALPHA*(sines[0]-a), b+ALPHA*(sines[1]-b))
        self.samples.append((stamp, sines[0], sines[1]))
        while self.samples and stamp-self.samples[0][0] > WINDOW_S:
            self.samples.pop(0)

    def observed_s(self):
        return 0.0 if len(self.samples) < 2 else self.samples[-1][0]-self.samples[0][0]

    def axis(self):
        """Indice (1 ou 2) do par de bordas que mais oscila."""
        spans = [max(s[i] for s in self.samples)-min(s[i] for s in self.samples) for i in (1, 2)]
        return 1 if spans[0] >= spans[1] else 2

    def span_deg(self):
        """Excursao pico a pico do pitch na janela (graus)."""
        if len(self.samples) < 2:
            return 0.0
        i = self.axis()
        values = [max(-1.0, min(1.0, s[i])) for s in self.samples]
        return math.degrees(math.asin(max(values))-math.asin(min(values)))

    def tilting(self, observe_s, span_deg):
        """True/False; None enquanto nao observou o bastante para dizer."""
        if self.span_deg() >= span_deg:
            return True
        return None if self.observed_s() < observe_s else False

    def crossings(self):
        if len(self.samples) < 2:
            return []
        i = self.axis()
        raw = []
        steps = [b[0]-a[0] for a, b in zip(self.samples, self.samples[1:]) if b[0]-a[0] <= GAP_S]
        # O filtro exponencial atrasa o sinal de (1-a)/a amostras.
        lag = (1-ALPHA)/ALPHA*(sum(steps)/len(steps)) if steps else 0.0
        for before, after in zip(self.samples, self.samples[1:]):
            if after[0]-before[0] > GAP_S:
                continue
            if before[i] == 0.0 or before[i]*after[i] < 0:
                fraction = before[i]/(before[i]-after[i]) if before[i] != after[i] else 0.0
                raw.append(before[0]+fraction*(after[0]-before[0])-lag)
        merged = []
        for stamp in raw:
            if merged and stamp-merged[-1][-1] < SAME_CROSSING_S:
                merged[-1].append(stamp)
            else:
                merged.append([stamp])
        return [sum(group)/len(group) for group in merged]

    def half_period(self):
        crossings = self.crossings()
        if len(crossings) < 2:
            return None
        # Um cruzamento pode ter caido num buraco: cada intervalo vale um numero
        # inteiro de meios periodos, contado pelo menor intervalo visto.
        gaps = [b-a for a, b in zip(crossings, crossings[1:])]
        counts = [max(1, round(gap/min(gaps))) for gap in gaps]
        return sum(gaps)/sum(counts)

    def next_level(self, after):
        """Primeiro instante >= `after` em que o prato passa pelo nivel."""
        half = self.half_period()
        if half is None or half <= 0:
            return None
        last = self.crossings()[-1]
        return last+max(0, math.ceil((after-last)/half))*half
