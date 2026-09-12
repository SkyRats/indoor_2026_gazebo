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


def scan_corridor(msg, vx, vy, radius, start=0.0):
    """O mesmo, direto de um LaserScan, devolvendo tambem se a varredura serve.

    Uma varredura com NaN, com eco abaixo do minimo do sensor ou vinda de
    outro frame nao e uma varredura ruim: e uma varredura que nao se sabe ler.
    """
    values = list(msg.ranges)
    if (not values or msg.header.frame_id != 'lidar_link'
            or any(math.isnan(x) or x < msg.range_min for x in values)):
        return None
    ranges = numpy.asarray(values, dtype=float)
    angles = msg.angle_min+numpy.arange(len(ranges))*msg.angle_increment
    usable = numpy.isfinite(ranges) & (ranges <= msg.range_max)
    # O frame do LiDAR so difere do base_link em z, entao x e y do eco sao os
    # do corpo e a projecao no rumo comandado e direta.
    points = numpy.column_stack((ranges[usable]*numpy.cos(angles[usable]),
                                 ranges[usable]*numpy.sin(angles[usable])))
    return clearance(points, vx, vy, radius, start)
