# ADR 0025 — Pouso de precisão sobre a plataforma móvel do rulebook (ArUco id 1)

**Status:** aceito, com voos de evidência nos modos 1 (translação) e 2 (translação + pitch) · **Data:** 20/set/2026
**Estende:** [ADR 0024](0024-pouso-de-precisao-sobre-aruco-lateral.md), [ADR 0023](0023-arena-gerada-do-rulebook-v5-e-entrada-lateral.md)

## Contexto

O Rulebook V5 multiplica o bônus de pouso pelo tipo de plataforma: 1 pt fixa,
1,5 pt transladando a 0,1 m/s, 2 pt transladando com pitch de ±15°, e o bônus
conta para cada missão encadeada no voo. O ADR 0024 pousa nos ArUcos fixos do
fim das passagens; a plataforma oficial (id 1, prato de 0,80 m a ~0,66 m do
piso, curso de 1,0 m) fica no **início** da arena, a 4,5 m à direita da
decolagem — ~9 m de volta a partir do círculo das caixas.

## Decisão

1. **`precision_land.target`** (`side_markers` | `platform`). O comportamento é
   o mesmo; muda o alvo e o que se sabe dele. Perfil novo
   `sim_m3_circuit_platform`, que estende o `sim_m3_circuit_land` sem alterá-lo.
   `sim_arena.landing_platform_mode` (0–2) escolhe o modo do prato por run: o
   lançador gera uma cópia do modelo com o `<mode>` pedido; o modelo versionado
   não muda.
2. **A volta é voada de frente.** O escudo confere o corredor na direção do
   movimento e a ZED só vê à frente: trechos com mais de 3 m começam com guinada
   para o destino. Rota: ponto da passagem lateral, depois o alvo, a
   `platform_transit_height` (2,0 m — o prato está a 0,66 m).
3. **Altura sobre o marcador vem do tamanho dele na imagem**
   (`marker_size_m` × focal ÷ lado em px), não do rangefinder: sobre o prato o
   rangefinder mede ora o prato, ora o piso.
4. **Posição do marcador em odom compensada de atitude.** A câmera é fixa no
   corpo; acompanhando um alvo que anda o veículo inclina, e sem compensar o
   marcador parado "andava" na estimativa.
5. **Velocidade do alvo é a do rulebook, não a diferença finita.** Da medida
   filtrada aproveita-se só o **sentido** no eixo do curso (a lateral da
   decolagem); o módulo é `platform_speed_mps`. A diferença crua trazia
   0,08 m/s num eixo em que o prato não anda e levou o veículo à borda (run
   `20260920T062505`). Centralização e descida usam essa velocidade como
   *feed-forward*.
6. **Descida cega só longe da ponta do curso** (`commit_margin_m`): abaixo de
   0,90 m a câmera de 90° não enquadra mais o marcador de 0,80 m e vale a
   previsão posição + velocidade × tempo (adiantada de `lead_time_s`). Perto da
   ponta espera na altura, acompanhando. A previsão também **inverte na ponta**
   (`bounce`), em vez de seguir reto para fora do trilho.
7. **A descida final desacelera** (`FINAL_DESCENT_MIN` + ganho × altura que
   falta). O escudo só deixa descer enquanto altura > frenagem(vz) + raio e,
   quando veta, troca o comando **inteiro** por zeros: a 0,3 m/s vetou a 0,42 m,
   o veículo parou de acompanhar o prato por 3,5 s, pousou na borda e tombou
   (run `20260920T065348`). O escudo não foi alterado; o comportamento é que
   passou a pedir só o que cabe na regra. Um teste confere a rampa contra os
   parâmetros do escudo do perfil.
8. **O toque é corte de motores, não LAND.** A cadeia entrega a `land_height`
   (0,33 m de rangefinder, ~0,14 m de queda), ainda acompanhando o prato, e quem
   voa a missão corta os motores ali. LAND não serve num prato que anda: segura
   posição — ficou 2,5 s parado a 0,39 m do prato e custou 12,5 cm (run
   `20260920T070259`) — e, pousado, vê o veículo "derivar", inclina com os
   motores ligados e se joga para fora (run `20260920T063828`, 2,1 m do prato).
   O desarme normal o autopiloto recusa em voo (run `20260920T064510`); o corte
   é o desarme forçado da MAVLink (`MAV_CMD_COMPONENT_ARM_DISARM`, param2 =
   21196), enviado por `tools/fly_mission1.py` numa conexão aberta antes da
   decolagem. É ferramenta de quem voa, como o LAND do ADR 0024: nenhum
   comportamento troca modo ou desarma.
9. **Prato que arfa (modo 2): o toque tem hora.** Queda de 0,14 m sobre uma
   rampa de 9° é uma perna só no chão, quique e capotagem (run
   `20260920T072246`: rastreio a 1 cm do centro e roll de 128° depois do toque;
   `20260920T072710`: caiu fora do prato). Nivelado é o mesmo toque do modo 1.
   `mission/platform_tilt.py` mede o pitch **pela câmera**: a borda do marcador
   que sobe fica mais perto e aparece maior que a oposta —
   sen θ = (h/s)·(L₁−L₂)/(L₁+L₂), 15 % de diferença a 1,3 m, com sinal (o
   encurtamento cos θ = 0,97 não tem sinal e é fraco). O detector passou a
   publicar `corners_px`. Só contam amostras com o veículo nivelado (< 2,5°): a
   medida é relativa à câmera. O rulebook não fixa o período do pitch, então o
   meio período é **medido** pelos cruzamentos por zero. A política:
   - não trava a descida cega antes de saber se o prato arfa
     (`tilt_observe_s`, `tilt_span_deg`) e, se arfa, antes de ver dois níveis
     (`MEDINDO_PITCH_DO_PRATO`);
   - em `land_height` espera, acompanhando o prato, e só entrega (`done`)
     `touchdown_lead_s` antes do próximo nível previsto
     (`AGUARDANDO_PRATO_NIVELADO`).
   Prato que não arfa (modos 0 e 1) não espera nada. Perfil
   `sim_m3_circuit_platform_pitch`.
10. **Avaliador:** o toque é medido contra a pose do elo `plate` na verdade do
   Gazebo, 1 s depois do corte e de novo 10 s depois (mais que um ciclo de
   pitch; vale a segunda — pousar e escorregar para fora não conta), e o veículo tem de estar **em cima** do prato;
   PASS até 0,25 m do centro (o prato tem 0,40 m de meia-largura).

## Evidência

Todos os runs abaixo são do circuito completo (entrada lateral → janelas,
barras, tubos → cone na caixa quente → volta → pouso), `sitl_gps`. Tabela
completa, com as falhas que levaram a cada decisão, em
[validation.md](../validation.md).

- **Modo 1 (translação), `sim_m3_circuit_platform`:** `20260920T070936`,
  `20260920T071406`, `20260920T071844` — três PASS seguidos, toque a 1,4 / 11,9 /
  2,6 cm do centro do prato. Depois de entrar o gate de pitch:
  `20260920T075530` PASS a 7,9 cm; `20260920T075142` pousou a 4,6 cm mas o voo é
  FAIL porque encostou no poste de trás do quadro de tubos (−3,3 cm), a margem
  fina já conhecida do circuito, fora do escopo deste ADR.
- **Modo 2 (translação + pitch ±15°), `sim_m3_circuit_platform_pitch`:** sem
  sincronizar o toque, 0 de 2 (`20260920T072246`, `20260920T072710`). Com a fase
  medida pela câmera, `20260920T073222` e `20260920T073659` — dois PASS seguidos,
  9,9 e 6,1 cm. No primeiro, meio período medido 3,98 s (real 4,0), excursão
  28,7° (real 30°), prato a ≈ 1° no toque; depois o veículo fica assentado
  acompanhando a inclinação do prato.
- **Regressão do alvo fixo, `sim_m3_circuit_land`:** `20260920T075956` PASS,
  1,4 cm do ArUco lateral (a rampa da descida final vale para os dois alvos).

São poucos voos por modo: mostram que funciona, não medem taxa de sucesso.

## Consequências e limites

- No modo 2 a espera pelo nível é cega (até ~4 s a 0,33 m): o erro de posição
  cresce com ela (6–10 cm nos voos de evidência, contra 1–3 cm típicos do modo
  1). Sincronizar o início da descida com a fase encurtaria isso; não foi feito.
- O contato do prato no simulador é pouco amortecido (`kd` = 100): o quique é
  pior que o de um prato real de OSB. A arena não foi alterada para facilitar.
- A queda de ~0,14 m com motor cortado é consequência do raio vertical do
  escudo (0,17 m) mais a margem de frenagem (0,10 m). No drone real isso precisa
  ser revisto antes de qualquer tentativa: ou o escudo ganha uma regra de toque
  explícita, ou o toque passa a ser do autopiloto com alvo de pouso móvel
  (`LANDING_TARGET`).
- O corte de motores existe só no simulador (porta MAVLink TCP do SITL). No
  hardware o dono do enlace MAVLink é o `fc_rangefinder` (um recurso, um dono).
- Vale para `sitl_gps`. A posição nominal do prato vem da odometria desde a
  decolagem; com VIO a deriva acumulada em ~25 m de voo entra direto no ponto de
  aquisição (o marcador de 0,80 m a 1,35 m de altura dá ~±1 m de tolerância).
