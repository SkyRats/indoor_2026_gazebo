# ADR 0021 — A caixa quente é achada visitando caixa a caixa e centralizada pela câmera térmica inferior

**Status:** aceito; a busca por visita a posições esperadas foi superada pelo [ADR 0022](0022-arena-cotada-e-varredura-do-circulo-das-caixas.md) (a centralização por servo visual continua) · **Data:** 14/set/2026
**Estende:** [ADR 0019](0019-circuito-da-missao-1-por-bastoes.md)
**Depende de:** [mission3_hotbox.md](../mission3_hotbox.md) (guarda de soltura)

## Contexto

A Missão 3 pede soltar um cone sobre a única caixa quente de três, em
`x = 11,2 m`, logo depois da segunda janela. Já existiam o backend
radiométrico do simulador, o detector `/perception/hot_boxes` e a guarda
`hotbox_release`, que chama `/payload/release` só com NOMINAL, exatamente
uma região quente, centro dentro de 8 % de meio quadro, rangefinder entre
0,50 e 1,50 m, 0,5 s contínuos e atuador `ARMED`. Faltava quem leva o drone
até lá e o centraliza.

O circuito da Missão 1 fecha com o veículo entregue pela segunda travessia
da janela (run `20260914T161805`: `ATRAVESSOU_ODOM` em x = 10,56, parado em
(10,79, −0,46), z ≈ 1,6 m).

A câmera térmica real tem **32 × 32 pixels** (informado em 14/set/2026). A
1,2 m de altura o quadro (FOV 0,977 rad) cobre 1,28 m e as três caixas
cabem nele, mas cada caixa vira ~10 × 7 px e o "centro da região" não
localiza nada com 8 % de tolerância. A 0,60 m o quadro cobre 0,64 m — uma
caixa inteira (0,40 × 0,28 m, ~20 × 14 px) e nada da vizinha (0,45 m entre
centros).

## Decisão

Um quinto comportamento, `hotbox_seek` (`mission/hotbox_seek.py`), no mesmo
molde dos da Missão 1: espera o bastão, propõe velocidade pela cadeia,
publica status. Estágios `waiting → search → centre → done`.

1. **Bastão da janela 2.** `handover.window2_handover_complete`: status da
   janela com `stage == 'done'`, `abort is None` e `crossings >= 2`.
2. **`search` visita as caixas, uma por vez, por odometria.** A partir da
   pose do bastão, as posições esperadas ficam `box_ahead_m` (0,50) à
   frente e `row_lateral_m` (0,35) à esquerda da linha de cruzamento da
   janela 2 (janela azul em y = −0,35, fileira centrada em y = 0), com
   `box_spacing_m` (0,45) entre elas. Ordem: da mais próxima para a mais
   distante. Altura `search_height` 0,60 m pelo rangefinder. Sobre cada
   posição (raio `arrive_tolerance` 0,08 m) o veículo para `dwell_s` (1,0 s)
   lendo o detector; exatamente uma região quente fresca por 3 amostras
   seguidas — parado ou em trânsito — leva a `centre`. Sem calor nas três,
   `CAIXA_QUENTE_NAO_ENCONTRADA` e parada; quem pousa é a ferramenta.
3. **`centre` é servo visual pela câmera inferior.** O erro em pixels vira
   deslocamento no chão com a altura do rangefinder e a focal de
   `/thermal/camera_info` (`ground_offset`), P com `centre_gain` 0,8 e teto
   0,15 m/s, altura mantida. A convenção pixel → corpo está provada por uma
   cena sintética renderizada pelo próprio simulador
   (`test_hotbox_seek_policy.py`), não só derivada da montagem.
4. **Quem solta continua sendo a guarda.** `hotbox_seek` só lê
   `/autonomy/hotbox/status`; ao ver `RELEASED` vai a `done` e propõe zero
   (não `None`: não há sucessor).
5. **O simulador passa a 32 × 32.** `thermal_camera_sim` gera o que o sensor
   real gera; `thermal_detection.min_area_px` 6 continua válido (caixa a
   0,6 m ≈ 280 px; a 1,2 m ≈ 70 px).

## O que não é

- Não procura fora das três posições: sem calor, desiste.
- Não desce para soltar: solta da altura de busca, que está dentro do
  envelope da guarda.
- Não confirma a queda do cone: isso é a verdade do simulador, medida pela
  ferramenta (`fly_mission1.py --hotbox`: cone dentro do topo da caixa 2,
  |x − 11,2| ≤ 0,198, |y| ≤ 0,139).
- Não corrige a deriva de odometria entre a janela 2 e as caixas além do
  que o quadro de 0,64 m tolera (±0,18 m em y com a caixa de 0,28 m).

## O que ainda não foi medido

Tudo desta manobra: nenhum número acima vem de voo. A primeira validação é
o circuito completo com `sim_m3_circuit`; os números que sobreviverem ao
voo vão para `validation.md`.
