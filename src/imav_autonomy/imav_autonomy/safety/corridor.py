"""Distancia ao obstaculo no corredor de uma direcao, sem ROS.

Existe como funcao, e nao como metodo do escudo, porque **duas** partes
precisam da mesma resposta e uma discordancia entre elas seria silenciosa: o
`safety_shield` pergunta "posso avancar?" e o `bar_cross` pergunta "a barra
ainda esta no caminho?". Se cada um medisse o corredor do seu jeito, o
comportamento poderia declarar caminho livre enquanto o escudo ainda vetasse,
e o veiculo ficaria propondo avanco contra um veto — parado, sem ninguem
conseguir dizer por que.

O modelo e o do ADR 0014: so contam ecos a frente ao longo do rumo comandado,
dentro de meia-largura `radius`. Sem rumo nao ha direcao a proteger e o minimo
global volta a valer.
"""
import math

import numpy


def clearance(points, vx, vy, radius, start=0.0):
    """Metros ate o eco mais proximo no corredor; `inf` se nao ha nenhum.

    `points` e um Nx2 em eixos do corpo, ou None quando a varredura nao e
    confiavel — e nesse caso a resposta e 0.0, que e o valor que veta tudo:
    varredura desconhecida nao e caminho livre (invariante 3).

    `start` e onde o corredor comeca, medido do centro do veiculo. O padrao
    zero preserva o escudo exatamente como o ADR 0014 o deixou: para **frear**,
    contar o que esta rente ao veiculo e a conservadoria certa.

    Quem pergunta "o obstaculo ainda esta no meu caminho" precisa do
    contrario. Medido em voo, leituras consecutivas do comportamento:

        3.85, 0.11, 0.83, 0.82, 0.81, 3.78, 3.76, 3.76, 0.00, 3.74, 0.00, 3.72

    Zero metro nao e obstaculo: e um eco a 0.23 m **de lado** e poucos
    centimetros a frente — a borda do painel da janela, ao lado do veiculo —
    que entra no corredor porque `along > 0` aceita qualquer coisa adiante do
    centro. Em 802 ticks, 191 leram abaixo de 0.3 m e 20% pularam mais de
    0.5 m entre ticks vizinhos.

    O efeito nao e ruido: e **indeterminismo de comportamento**. Cada decisao
    le um numero que pisca, entao a mesma missao toma caminhos diferentes a
    cada execucao — uma vez o pico calha de abrir e o veiculo passa por cima
    da barra, outra vez calha de fechar e ele nem comeca a subir.
    """
    if points is None:
        return 0.0
    if not len(points):
        return math.inf
    speed = math.hypot(vx, vy)
    if speed < 1e-3:
        return float(numpy.linalg.norm(points, axis=1).min())
    heading = numpy.array([vx, vy])/speed
    along = points @ heading
    lateral = numpy.abs(points @ numpy.array([-heading[1], heading[0]]))
    inside = (along > start) & (lateral <= radius)
    return float(along[inside].min()) if inside.any() else math.inf


def scan_readable(msg):
    """Se a varredura se sabe ler: tem ecos, esta em eixos do corpo e nao tem NaN.

    NaN nao e obstaculo nem ausencia: e um sensor que nao respondeu, e a
    resposta segura para isso e vetar (invariante 3).

    O frame e `base_link` porque a varredura e derivada da profundidade
    estereo ja em eixos do corpo (ADR 0020); o LiDAR 2D que a produzia antes
    queimou e saiu do veiculo.
    """
    values = list(msg.ranges)
    return bool(values) and msg.header.frame_id == 'base_link' \
        and not any(math.isnan(x) for x in values)


def scan_points(msg, self_radius=0.0):
    """Ecos validos como Nx2 em eixos do corpo, ou None se a varredura nao serve.

    `self_radius` e a propria fuselagem: eco a menos que isso do sensor nao e
    um obstaculo que se possa evitar — ou e o veiculo (helices, pernas, cabo)
    ou ja e colisao — e sai como o raio no minimo. O escudo passa o `radius`
    dele, que e a meia-largura que ele mesmo protege; a frenagem nunca
    libera nada mais perto que `radius + margem`, entao esse disco nao
    protegia nada, so vetava.

    Eco **no minimo do sensor ou abaixo** nao e um obstaculo a 0.10 m: e a
    convencao do LaserScan para "retorno invalido", e no Gazebo e o valor que
    o raio devolve ao cruzar a propria fuselagem em movimento. Medido no run
    20260913T073832 (circuito da Missao 1): 23% das varreduras em voo traziam
    de 1 a 31 raios em 0.10 m, a frente (+-25 graus) e dos lados (+-90); cada
    um entrava no corredor, o filtro temporal o segurava por 0.5 s e o escudo
    trocou 72% dos comandos pelo envelope de parada — o veiculo pedia 0.4 m/s
    e andava a 0.05. A regra antiga descartava a varredura inteira quando um
    raio ficava *abaixo* do minimo, e aceitava como eco o raio *igual* a ele.
    Agora ambos sao descartados raio a raio, como o `inf` de "nada ate o
    alcance maximo": um obstaculo real a 10 cm do corpo e visto pelos raios
    vizinhos, que devolvem mais que o minimo.
    """
    if not scan_readable(msg):
        return None
    ranges = numpy.asarray(msg.ranges, dtype=float)
    angles = msg.angle_min+numpy.arange(len(ranges))*msg.angle_increment
    # Comparado em float32, que e o tipo do fio: `ranges` chega arredondado
    # (0.1 -> 0.10000000149) e `range_min` pode chegar como o float de Python
    # sem arredondar; em float64 o raio no minimo ficaria "acima" dele.
    usable = (numpy.isfinite(ranges)
              & (ranges.astype(numpy.float32) > numpy.float32(msg.range_min))
              & (ranges > self_radius)
              & (ranges <= msg.range_max))
    # A varredura ja esta em eixos do corpo, entao a projecao no rumo
    # comandado e direta.
    return numpy.column_stack((ranges[usable]*numpy.cos(angles[usable]),
                               ranges[usable]*numpy.sin(angles[usable])))


def scan_corridor(msg, vx, vy, radius, start=0.0):
    """O mesmo, direto de um LaserScan, devolvendo None se ela nao se sabe ler."""
    points = scan_points(msg)
    if points is None:
        return None
    return clearance(points, vx, vy, radius, start)


def gap_centre(points, forward_max, lateral_max):
    """Meio do vao lateral livre a frente, em eixos do corpo, ou None.

    Passar **entre** dois postes exige estar entre eles, e a linha herdada da
    etapa anterior nao tem por que estar. Medido em voo: saindo da janela em
    y = -0.43 e com os postes das barras azuis em y = +-0.75, o poste da
    esquerda ficava a 0.32 m do veiculo — dentro do corredor de 0.23 m de
    meia-largura por pouco, e perto o bastante para o escudo vetar o avanco
    a qualquer velocidade acima de 0.15 m/s. Centrado, ele iria para 0.75 m e
    sairia do corredor por completo.

    Devolve None quando falta obstaculo de um dos lados: sem os dois nao ha
    vao definido, e inventar um centro seria pior que nao corrigir.
    """
    if points is None or not len(points):
        return None
    ahead = points[(points[:, 0] > 0) & (points[:, 0] <= forward_max)
                   & (numpy.abs(points[:, 1]) <= lateral_max)]
    if not len(ahead):
        return None
    left = ahead[ahead[:, 1] > 0]
    right = ahead[ahead[:, 1] < 0]
    if not len(left) or not len(right):
        return None
    return float((left[:, 1].min()+right[:, 1].max())/2)


def scan_gap_centre(msg, forward_max, lateral_max):
    """O mesmo, direto de um LaserScan; None se a varredura nao serve."""
    values = list(msg.ranges)
    if (not values or msg.header.frame_id != 'lidar_link'
            or any(math.isnan(x) or x < msg.range_min for x in values)):
        return None
    ranges = numpy.asarray(values, dtype=float)
    angles = msg.angle_min+numpy.arange(len(ranges))*msg.angle_increment
    usable = numpy.isfinite(ranges) & (ranges <= msg.range_max)
    points = numpy.column_stack((ranges[usable]*numpy.cos(angles[usable]),
                                 ranges[usable]*numpy.sin(angles[usable])))
    return gap_centre(points, forward_max, lateral_max)
