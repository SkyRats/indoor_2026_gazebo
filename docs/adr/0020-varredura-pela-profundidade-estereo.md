# ADR 0020 — A varredura horizontal sai da profundidade estéreo

**Status:** aceito · **Data:** 13/set/2026
**Supera em parte:** [ADR 0010](0010-guinada-do-painel-pelo-lidar.md)
**Revisa:** [ADR 0014](0014-frenagem-na-direcao-do-movimento.md),
[ADR 0018](0018-aquisicao-tracking-e-clearance-visual.md),
[ADR 0019](0019-circuito-da-missao-1-por-bastoes.md)

## Contexto

O LiDAR 2D queimou em 13/set/2026 e o veículo segue sem ele. Não há outro
sensor de distância no plano do voo: sobram a ZED Mini (estéreo), a câmera
inferior e o rangefinder para baixo.

Sem `/scan` a pilha nem sai do HOLD: o `health_supervisor` o lista como
obrigatório e o `safety_shield` recusa toda proposta com `scan_ausente`. A
janela também trava, não por falta de guinada — o plano da profundidade já
era o fallback — mas porque a aquisição exige um painel confirmado pela
varredura (`panel_confirmed`, `panel_range_m`). E o `tube_pass` reconhece o
quadro de tubos por agrupamentos de ecos da varredura.

## Decisão

**O contrato `/scan` fica; muda a origem** (ADR 0005). Um nó novo,
`depth_scan`, deriva uma `LaserScan` da imagem de profundidade estéreo:

- toma a faixa horizontal da nuvem com a altura do envelope do veículo
  (`vehicle.envelope_height`, ±0,08 m em torno do `base_link`);
- reduz cada setor de 0,25° ao eco mais próximo, em eixos do corpo;
- publica em `base_link`, no carimbo do quadro de profundidade, à taxa da
  profundidade (`perception.max_rate`, 8 Hz);
- `inf` onde nenhum pixel da faixa retornou; nunca NaN.

Supervisor, escudo, `bar_cross`, `bar_under`, `tube_pass` e o detector de
janelas continuam lendo `/scan` sem alteração de lógica. A cadeia de
profundidade sobe sempre, mesmo com `launch.perception: false`, porque o
escudo depende dela. Com injeção de falhas o `depth_scan` publica em
`/sim/raw/scan` e o injetor é o dono de `/scan`, como já era.

O LiDAR sai do modelo do simulador. A simulação acompanha o veículo, não o
contrário; um LiDAR simulado validaria um caminho que o drone não tem.

## O que a varredura da estéreo não é

| propriedade | LiDAR 2D | faixa da estéreo |
|---|---|---|
| cobertura | 360° | campo de visão da câmera (90°) |
| superfície sem textura | mede | **não mede** — vira `inf`, "livre" |
| alcance mínimo | 0,10 m | `perception.min_depth` (0,30 m) |
| taxa | 15 Hz | 8 Hz (a da profundidade) |
| espessura | plano de 2 cm | envelope do veículo (0,16 m) |
| ruído a 1,7 m | 0,01 m | ~0,01 m por 1/16 px de disparidade; não medido |

Três consequências, ditas pelo nome:

1. **Lateral e ré ficam sem varredura.** O corredor de um rumo sem raios lê
   "livre" (ADR 0014). A alternativa — vetar todo movimento fora do setor —
   pararia o alinhamento lateral da janela e a diagonal dos tubos. O veículo
   real tem exatamente essa cegueira, e a simulação mostra o mesmo.
2. **Parede lisa é invisível.** Onde a estéreo não casa, não há eco, e o
   escudo não distingue "sem textura" de "sem obstáculo". O `-inf` da ZED
   (perto demais) vira eco em `min_depth`, que é a leitura conservadora; o
   NaN, não. A arena tem painéis pintados e tapete; o hall em volta, não
   necessariamente.
3. **A guinada do painel deixou de ter evidência independente.** A reta do
   ADR 0010 agora é ajustada sobre a mesma profundidade que gera o plano da
   visão. O teste de coerência entre reta e plano continua pegando plano
   ruim, mas não é mais um segundo sensor. O 0,14° do LiDAR não vale mais e
   não foi remedido.

A faixa com a altura do envelope é deliberada: obstáculo em qualquer altura
do que o veículo ocupa conta, e uma barra 0,25 m abaixo do centro não. É a
mesma pergunta que o plano do LiDAR respondia, só que sobre o corpo inteiro.

## O que o campo de visão mudou no `tube_pass`

Dois voos do circuito, um problema cada:

1. **Run `20260914T020244` — `ESTOURO_APPROACH`.** O bastão chega a ~0,5 m
   do plano frontal; dali os postes (y = ±0,5) estão a ±45°, fora do ±35°
   medidos da estéreo (bancada de 14/set, ver "Medido na bancada" abaixo; a
   faixa esquerda do SGBM não tem disparidade). O
   comportamento andou 1,09 m "procurando" até parar no poste de trás. A
   resposta é a do ADR 0018: **medir enquanto se vê, progredir por odom**.
   O quadro visto ainda em `waiting`, por baixo das barras azuis (postes a
   ±20°), fica lembrado em odom (`remember`/`recall`) e a aproximação o usa
   quando os postes somem (`APROXIMANDO_MEMORIA`, `ALINHANDO_MEMORIA`).
2. **Run `20260914T021720` — colisão com o poste frontal esquerdo.** Alinhado
   pela memória, na travessia a referência lateral caiu em `find_back_post`,
   que aceitava qualquer eco compacto a menos de 0,6 m do eixo — e o único
   poste que cabia na estéreo era o frontal esquerdo. Tomado por poste de
   trás, o "centro" puxou o veículo para cima dele (y = 0,48 no plano). O
   poste de trás agora tem lugar previsto pela memória (`frame_depth` além
   do plano, no centro), e sem memória só conta eco a menos de um quarto da
   largura do eixo.

O mesmo voo expôs um defeito antigo: no failsafe que a colisão disparou,
o `/ap/status` inválido do AP_DDS derrubou escudo, supervisor e `bar_under`
porque a recuperação do `take` falho lia `node.callback_groups`, que não
existe no rclpy Humble. A recuperação agora percorre os grupos pelas
entidades do nó, e há teste com nó real.

`scan_max_age` dos comportamentos subiu para 0,45 s: com 0,30, 3% dos ticks
liam `LIDAR_VELHO` (o SGBM leva ~110 ms por quadro a 8 Hz) e cada um parava
o veículo.

## A janela vermelha de 400 mm ficou fora do alcance da varredura

Run `20260914T023305`: janela azul, barra vermelha, barras azuis e tubos
passaram; a segunda janela (vermelha, 400 × 400, moldura interna de 370 mm)
não. O veículo parou a 0,32 m do painel por 120 s com o escudo vetando o
avanço pelo corredor: além das bordas do vão (±0,19 m), a varredura trazia
um eco persistente a 0,43 m e y = +0,14 — dentro do corredor de 0,17 m — onde
o modelo da arena não tem nada.

Dois pares estéreo capturados nessa pose (teleporte, só para diagnóstico)
reproduzem o eco: com o veículo centrado a faixa está limpa (bordas em
−0,206 e +0,185); 4 cm fora do centro o SGBM em modo 3WAY cria o eco a
+0,144 (bloco 3: +0,158; bloco 7: +0,177), e o modo HH não cria. Só que HH
custa 282 ms por quadro contra 109 ms do 3WAY nesta máquina, e a percepção
já corre a 8 Hz no limite.

Com 15 mm de folga por lado entre corredor e moldura, a vermelha exige uma
varredura sem artefato a 0,3 m que a estéreo não entrega hoje. O perfil
`sim_m1_gps_circuit_blue` faz a segunda janela pela azul (600 × 500, folga
de 11 cm; 0,5 pt em vez de 1 pt). A vermelha fica no perfil-pai, para
quando a varredura merecer — ou para um LiDAR novo.

## Renomeações

`lidar_*` virou `scan_*` onde o nome descrevia a varredura, não o sensor
(`perception.scan_*`, `*.scan_max_age`, `fault_injection.scan_loss_*`);
`sensors.lidar_*` deixou de existir. Tabela em
[configuration.md](../configuration.md#migração-de-nomes). `scan_max_age`
subiu de 0,15 para 0,30 s: dois períodos a 8 Hz e folga.

## Medido na bancada (14/set/2026)

Registro de medida, não decisão nova: `tools/calibrate_scan.py` teleporta o
veículo em poses conhecidas e compara o `/scan` medido contra o ray-casting
2D da arena e do `indoor_hall` ao redor (`perception/arena_raycast.py`).
Corrida válida (a pose tem de ser republicada durante toda a coleta de
amostras, não só no settle):
`artifacts/scan_calibration/20260914T032537.595657Z-sim-sim_m1_perception_hall_segurado/`
(9 poses). Números completos e a consequência para o bastão em
[validation.md](../validation.md#calibração-da-varredura-estéreo-14-de-setembro-de-2026);
aqui, o resumo:

- Erro casado abaixo de 2 m: viés −12..+13 mm, rmse 7..14 mm. Entre 2 e 4 m:
  viés −24..+47 mm, rmse 45..65 mm.
- **Setor útil medido: ±35°**, não os "~70°" estimados antes — contra ±44,9°
  de cobertura geométrica da câmera. Raios perdidos com esperado < 3,5 m por
  faixa de 5° de |ângulo| (excluída a pose da barra vermelha, abaixo): quase
  nada até 30° (pico de 14 em 0–5°, que é o `tube_diag` modelado como poste
  vertical por esta ferramenta — ressalva do modelo esperado, não do
  sensor), e um salto para 108 (35°) e 80 (40°): casa até ~34° e esvazia a
  partir de 35°.
- A barra vermelha vista de frente a 0,8 m não aparece na varredura: 0 raios
  na barra, 164 perdidos no setor inteiro, e 18 ecos a 0,43 m em −9° — o
  artefato do modo 3WAY do StereoSGBM já descrito acima. **O escudo não vê
  essa barra pela varredura nesta pose.**
- No corredor de tubos, os postes frontais a ±40° (afastamento de 0,6 m) se
  perdem; a ±26,6° (afastamento maior) casam com 11 mm de rmse. O poste de
  trás, dentro do quadro, casa com 7 mm de rmse.
- Com ±35° de setor útil, ver os dois postes de um plano exige distância ≥
  meia-largura/tan(35°): 0,71 m do plano dos tubos e 1,07 m do plano das
  barras, antes de descontar a folga de aproximação do bastão (ADR 0019).

## Validação

O que já foi medido e o que ainda não, em [validation.md](../validation.md)
e no runbook. Número que justifica voo tem de vir de voo.
