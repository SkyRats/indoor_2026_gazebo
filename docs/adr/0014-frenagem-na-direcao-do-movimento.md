# ADR 0014 — Frear pelo que está no caminho, não pelo que está mais perto

**Status:** aceito · **Data:** 12/set/2026
**Supera:** o modelo de obstáculo do `safety_shield`; o resto do
[ADR 0002](0002-publisher-unico-de-comando.md) continua valendo

## Problema

O `safety_shield` vetava quando `distância ≤ parada(v) + raio`, com a
distância sendo o **mínimo da varredura de 360°**. Isso responde "o que está
mais perto", que não é a pergunta da frenagem.

A conta, com `raio = 0,23 m`, `latência = 0,2 s`, `desaceleração = 0,5 m/s²`
e `margem = 0,1 m`:

| v (m/s) | precisa enxergar mais que |
|---|---|
| **0,0** | **0,33 m** |
| 0,2 | 0,41 m |
| 0,6 | 0,81 m |

E o vão azul tem 600 mm para um drone de 333 mm: a borda do painel fica a
**0,13 m** do veículo durante a travessia.

`0,13 < 0,33` — **o veto disparava mesmo parado.** A etapa `traverse` nunca
chegou a executar em nenhum ensaio, então isto passou despercebido: o
comportamento não conseguia atravessar em velocidade nenhuma, e teria parado
cerca de 0,41 m antes do painel.

O mesmo modelo também vetava voar paralelo a uma parede a 0,30 m, parado, o
que não é risco nenhum. Não é um problema de janela; é o modelo medindo a
coisa errada.

## Decisão

A distância de frenagem passa a ser medida num **corredor em torno do vetor de
velocidade comandado**, com meia-largura igual ao `radius` do veículo. Só
contam ecos à frente ao longo desse eixo.

Sem rumo comandado não há direção a proteger, e o **mínimo global volta a
valer** — é exatamente o caso em que não se sabe para onde o veículo vai.

Isto é mais correto, e não mais frouxo. No modelo anterior um comando lateral
era avaliado contra o mínimo global, que podia estar do lado oposto ao
movimento; agora comando lateral é checado lateralmente.

## Por que a travessia passa a caber

Medido no perfil do LiDAR com o drone na altura da janela: as bordas do painel
ficam a ±0,30 m, fora do corredor de 0,23 m, e **pela abertura o LiDAR devolve
3,196 m** — a barra vermelha da Missão 1, que é obstáculo real e continua
sendo considerada. A parada a 0,6 m/s mais o raio dá 0,81 m, bem dentro dos
3,196 m disponíveis.

O shield continua com autoridade de veto, e nenhuma margem foi reduzida:
`radius`, `margin`, `latency` e `deceleration` estão como estavam. O que mudou
é **qual eco** entra na conta.

## O filtro temporal continua conservador

`TemporalObstacleFilter` guarda o mínimo recente dentro da janela de
persistência. Alimentado com a distância do corredor, ele segue conservador
quando o rumo muda: um eco próximo visto há pouco continua vetando até
expirar. A persistência de obstáculo fino do ADR original é preservada.

## Consequência sobre a folga

Com `radius = 0,23 m`, o corredor tem 0,46 m contra 0,60 m de vão: sobram
70 mm por lado. A folga física é 133 mm. **O shield passa a ser o limite
efetivo, mais apertado que a geometria** — que é a direção certa para uma
barreira de segurança, mas significa que um desalinhamento acima de 70 mm
aborta a travessia em vez de arranhar o painel.

## Velocidade de travessia

`window_traverse.crossing_speed` separa a travessia da aproximação. A deriva
acumula com **tempo**, não com distância: o trecho cego de 0,60 m leva 1,0 s a
0,6 m/s contra 3,0 s a 0,2 m/s, gastando menos do orçamento de 133 mm.

`safety_shield.max_speed` e `vehicle_command_bridge.max_speed` subiram de 0,35
para 0,70 por causa disso. O teto real continua sendo a frenagem: com 3,196 m
visíveis pela abertura, a parada só alcança esse valor perto de 1,6 m/s.

## Reforço

`test_safety_regressions.py` cobre os seis casos: parede ao lado não veta,
parede à frente veta, comando lateral é checado lateralmente, sem rumo volta o
mínimo global, varredura inválida é folga zero, e a travessia da janela passa
com a barra vermelha ainda contabilizada.

## Limites

Nada disto voou. O modelo foi verificado por teste unitário e pela geometria
medida do LiDAR, não por uma travessia bem-sucedida.

## Revisão — eco no mínimo do sensor (13/set/2026)

Primeiro voo medido elo a elo (run `20260913T073832`, circuito da Missão 1,
`chain_delivery` no relatório): o comportamento propôs movimento em 77 % das
mensagens, o árbitro passou todas, e o **shield trocou 72 % delas pelo
envelope de parada**. O AP recebeu velocidade em 16 % das mensagens; com o
limite de jerk dele, um pedido constante de 0,4 m/s virou um triângulo de
0,05–0,31 m/s (dataflash `PSCN.DVN`) e o veículo andou a ~0,05 m/s a missão
inteira — a "aproximação lenta" reclamada desde os primeiros voos.

A causa: em voo, 23 % das varreduras trazem de 1 a **617 dos 721 raios entre
0,10 e 0,18 m**, no hemisfério da frente; parado no solo não acontece (o
probe no chão passava 98 % das propostas). Um eco a 0,19 m de lado projeta
0,02 m à frente, entra no corredor (`start = 0`), o filtro temporal segura o
mínimo por 0,5 s, e cada varredura suja custava meio segundo parado. Os
comportamentos não sofriam porque o corredor deles começa em
`corridor_radius`. Um detalhe a mais: a regra antiga descartava a varredura
inteira quando um raio ficava *abaixo* de `range_min`, mas aceitava como eco
o raio *igual* a ele (o valor de "hit" saturado do Gazebo).

A hipótese das hélices (plano de varredura 7 mm acima do disco de colisão,
juntas cedendo sob empuxo) foi testada e **descartada**: com o LiDAR 3 cm
mais alto (run `20260913T075635`) os ecos continuaram iguais em número e
distância. A origem no Gazebo fica em aberto; o modelo voltou ao lugar.

Decisão: `safety/corridor.py::scan_points` descarta raio a raio o eco no
mínimo do sensor ou abaixo (retorno inválido, como o `inf` de "nada até o
alcance máximo") e o eco dentro da **própria fuselagem** (`self_radius`, que
o shield passa como o seu `radius`): a frenagem nunca libera nada mais perto
que `radius + margem`, então esse disco não protegia nada, só vetava — e um
veículo real tem pernas, cabos e hélices para devolver o mesmo eco. NaN
continua invalidando a varredura (invariante 3). Shield, comportamentos e
supervisor de saúde leem pela mesma função.

Medido no run `20260913T075635`, já com a regra: zero envelopes de parada no
shield durante o alinhamento, e a janela 1 atravessada 69 s após a decolagem
contra 120–157 s nos voos anteriores.

Reforço: `test_an_echo_at_the_sensor_minimum_is_an_invalid_return_not_an_
obstacle`, `test_echoes_inside_the_vehicle_footprint_are_the_vehicle_not_an_
obstacle` e vizinhos em `test_safety_regressions.py`. Medida a fechar com o
próximo voo do circuito: `chain_delivery.seguro.emergencia` deve cair de
0,72 para perto de zero e a velocidade real acompanhar a pedida.

**Adendo (13/set, run `20260913T203850`):** o raio da fuselagem é do veículo,
não do corredor. Quando o corredor do circuito caiu para 0,17 m (quadro de
tubos) e o filtro de ecos próprios o seguia, os ecos de 0,17–0,19 m entraram
no corredor e o shield trocou 56 % dos comandos pelo envelope — em todos os
estágios. `safety_shield.self_radius` (0,20 m, medido) passa a ser o filtro;
`radius` continua sendo o corredor. O shield também publica agora
`/autonomy/shield/status` com o motivo de cada veto, e o avaliador o
resume em `chain_delivery.escudo`.
