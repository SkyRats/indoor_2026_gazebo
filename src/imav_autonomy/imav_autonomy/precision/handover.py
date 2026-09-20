"""Bastoes entre comportamentos da Missao 1. Modulo puro, sem rclpy.

Cada comportamento so assume o veiculo quando o anterior **terminou de
fato**, lido no status publicado — condicao observavel, nunca tempo. O
predicado exige tres coisas: o estagio final, nenhum aborto e o ultimo
estagio de trabalho na lista de concluidos. Um comportamento que abortou fica
parado propondo zero, e o seguinte nunca recebe o bastao: e o certo, porque
continuar o circuito a partir de uma manobra que nao terminou seria voar as
cegas sobre o que deu errado.

A cadeia da Missao 1:

    window_traverse -> bar_cross -> bar_under -> tube_pass -> window_traverse (rearmada)

`window_handover_complete` vive em `perception.window_geometry` por razoes
historicas e continua sendo o primeiro elo.
"""


def _finished(status, last_stage):
    return (status.get('stage') == 'done'
            and status.get('abort') is None
            and last_stage in status.get('completed_stages', []))


def bar_handover_complete(status):
    """`bar_cross` entregou: desceu de volta a altura de entrada."""
    return _finished(status, 'descend')


def under_handover_complete(status):
    """`bar_under` entregou: subiu de volta a altura de entrada."""
    return _finished(status, 'climb')


def tubes_handover_complete(status):
    """`tube_pass` entregou: passou por cima da travessa e o poste de tras."""
    return _finished(status, 'pass')


def window2_handover_complete(status):
    """`window_traverse` entregou a segunda vez: o circuito da Missao 1 fechou.

    Nao e um estagio de trabalho concluido como os outros bastoes acima — a
    primeira travessia ja deixa `stage=='done'` e `abort is None`, e esse e
    o bastao de `perception.window_geometry.window_handover_complete` para o
    `bar_cross`. O que distingue a segunda travessia da primeira e a
    contagem: `crossings >= 2`. Bastao do `hotbox_seek` (Missao 3).
    """
    return (status.get('stage') == 'done'
            and status.get('abort') is None
            and status.get('crossings', 0) >= 2)


def room_crossing_requested(status):
    """`room_inspect` (Missao 2) chegou diante da parede da sala escura e PEDE a
    travessia do vao azul. Nao e um bastao de fim de estagio como os outros: e o
    pedido que rearma o `window_traverse` (e libera o tracker de janela) para
    mais uma travessia, igual as do percurso. O `room_inspect` fica calado
    enquanto espera, e reassume quando `crossings` aumentar."""
    return (status.get('stage') == 'enter' and status.get('abort') is None
            and bool(status.get('enabled')))


def hotbox_handover_complete(status):
    """`hotbox_seek` entregou: centralizou e a guarda soltou o cone.

    Bastao do `precision_land` (pouso de precisao). Exige `RELEASED`: terminar
    sem soltar nao e motivo para sair de cima da caixa.
    """
    return (status.get('stage') == 'done'
            and status.get('abort') is None
            and status.get('release_state') == 'RELEASED')


#: Nome antigo, do desvio lateral que o rulebook V4 nao permite (o quadro se
#: atravessa, Fig. 13b). Mantido so para quem ainda o importa.
dodge_handover_complete = tubes_handover_complete
