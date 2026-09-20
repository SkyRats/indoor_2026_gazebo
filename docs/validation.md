# Evidência de validação

Este documento registra o último checkpoint reproduzível. Resultados completos
continuam em `artifacts/runs/<id>/`, que é local e ignorado pelo Git.

## Checkpoint de 8 de setembro de 2026

O smoke test `20260908T001729.975973Z-smoke-sim_cuvslam` terminou com `PASS`,
sem checagens puladas e sem processos remanescentes. Ele validou no Ubuntu
22.04 x86_64:

- Gazebo Classic 11, ArduPilot SITL/AP_DDS e MicroXRCEAgent;
- imagens esquerda, direita e inferior, `/scan` derivado da profundidade estéreo (ADR 0020) e rangefinder;
- cuVSLAM com a câmera estéreo frontal e a IMU, a 30,15 Hz e 11 ms de latência
  observada;
- `/localization/odom` contínuo, TF `odom -> base_link` e ExternalNav em
  `/ap/tf`;
- supervisor `NOMINAL`, ausência de nomes duplicados e exatamente um publisher
  para cada tópico crítico;
- encerramento sem processos pertencentes ao run.

O mapa visual salvo depois de uma volta na arena está no run local
`20260908T223200.436199Z-sim-sim_cuvslam/cuvslam_map`. O serviço
`/visual_slam/save_map` retornou sucesso e produziu um `data.mdb` de 68 MiB.
A relocalização após reiniciar ainda não foi executada; esse mapa não está
declarado validado para missão.

Uma repetição do smoke (`20260908T225715.633571Z-smoke-sim_cuvslam`) falhou
porque o Gazebo entregou a odometria a 4,57 Hz: o cuVSLAM rejeitou intervalos
de imagem próximos de 200 ms e o supervisor permaneceu em `HOLD`. O resultado
foi preservado como `FAIL`; essa execução não substitui o `PASS` anterior.

Durante a investigação foi corrigida uma resolução duplicada: o SDF publicava
`640×480`, enquanto o conversor do cuVSLAM estava configurado como
`1280×720`. Na simulação, SDF e conversores agora usam exclusivamente
`sensors.camera_width` e `sensors.camera_height` do perfil. Uma execução
interativa posterior ficou `NOMINAL` e confirmou que a imagem frontal bruta e
a convertida eram ambas `640×480`, com médias de intensidade próximas de 130.

A mesma medição encontrou saturação na câmera inferior: média de intensidade
197 e 76,3% dos bytes em 255, contra aproximadamente 7,7% no par frontal. O
world e os parâmetros ópticos conferem com o legacy; a causa fotométrica ainda
precisa ser corrigida antes de usar essa câmera na odometria multicâmera. O
smoke atual valida chegada e geometria básica da imagem, não exposição.

## Calibração da varredura estéreo (14 de setembro de 2026)

Bancada, não voo: a pose vem de teleporte por `/set_entity_state`, o que
corrompe o EKF se algo estivesse voando na mesma pilha — nenhum número aqui
vale como validação de comportamento de voo, só a qualidade geométrica do
`/scan` parado contra o ray-casting da arena e do `indoor_hall` ao redor.
Ferramenta e procedimento em
[runbook.md](runbook.md#calibrar-a-varredura-estéreo-contra-a-geometria-bancada);
decisão e contrato da varredura no [ADR 0020](adr/0020-varredura-pela-profundidade-estereo.md).

Corrida válida (a pose precisa ser republicada durante toda a coleta, não só
durante o settle — as três primeiras tentativas mediram com o veículo caído
no chão sem avisar):
`artifacts/scan_calibration/20260914T032537.595657Z-sim-sim_m1_perception_hall_segurado/`
(9 poses, `calibration.json` + um PNG por pose).

- **Erro casado por faixa de distância** (raios com esperado e medido
  finitos, |erro| ≤ 0,10 m): abaixo de 2 m, viés entre −12 e +13 mm e rmse
  entre 7 e 14 mm (poses 1, 2, 5, 7, 8); entre 2 e 4 m, viés entre −24 e
  +47 mm e rmse entre 45 e 65 mm.
- **Setor útil.** Raios perdidos com esperado < 3,5 m, por |ângulo| em bins
  de 5°, excluindo a pose em frente à barra vermelha (perde por outro
  motivo, abaixo): 0–5° → 14 (é o `tube_diag` modelado como poste vertical
  pelo ray-casting — ressalva do modelo esperado, não do sensor); 10° → 2;
  20° → 1; 30° → 5; 35° → 108; 40° → 80. Casa até ~34° e esvazia a partir de
  35°: **setor útil medido ±35°**, contra ±44,9° de cobertura da câmera.
- **Barra vermelha de frente, a 0,8 m** (pose x=3,2 y=0 z=1,6): 0 raios
  tocam a barra, 164 raios perdidos ao longo de todo o setor, e 18 ecos a
  0,43 m em −9° — o artefato do modo 3WAY do StereoSGBM que o ADR 0020 já
  descreve. **O escudo não vê a barra vermelha pela varredura nesta pose.**
- **Corredor de tubos.** Pose a x=6,4 (afastamento de 0,6 m do quadro): os
  postes frontais ficam a ±40°, fora do setor útil — perdidos. Pose a
  x=6,0: os postes a ±26,6° casam, rmse 11 mm. Dentro do quadro, em
  (7,5, ±0,25, 0,76): o poste de trás casa, rmse 7 mm.
- **Consequência para o bastão da Missão 1** ([ADR 0019](adr/0019-circuito-da-missao-1-por-bastoes.md)):
  com ±35° de setor útil, ver os dois postes de um plano exige distância ≥
  meia-largura / tan(35°) — 0,71 m do plano dos tubos (postes a ±0,5 m) e
  1,07 m do plano das barras (postes a ±0,75 m), antes de descontar
  qualquer folga de aproximação.

## Circuito da Missão 1 (14 de setembro de 2026)

O voo `20260914T044733.409814Z-sim-sim_m1_gps_circuit_blue`, executado com
GUI em `ROS_DOMAIN_ID=76`, terminou `PASS` e pousou/desarmou automaticamente.
O relatório está em `artifacts/runs/<id>/flight/report.json` e registrou:

- barra vermelha cruzada com 0,195 m de menor folga vertical;
- barras azuis cruzadas por baixo com 0,186 m de folga;
- quadro de tubos cruzado com 0,069 m de menor margem;
- segunda janela azul cruzada, `crossings == 2`, com margens lateral de
  0,110 m e vertical de 0,101 m.

Esta evidência vale para Gazebo/SITL com localização `sitl_gps`. Ela comprova
o circuito simulado nessa execução; não valida iluminação real, ZED física ou
voo na Jetson.

## Missão 1 + Missão 3 na arena do Rulebook V5 (19/set/2026)

Perfil `sim_m3_circuit`, `tools/fly_mission1.py --altitude 1.37 --hotbox`,
arena gerada ([rulebook_v5_arena.md](rulebook_v5_arena.md)) com as três caixas
sorteadas a cada execução, decolagem na passagem lateral (`course_entry`).
Commit `a85a894`, **cinco execuções completas seguidas, todas `PASS`**, as três
últimas sem nenhuma alteração entre elas:

| run | vermelha (por cima) | azuis (por baixo) | tubos: postes frontais / de trás | janela 2: lateral / vertical | cone ao centro da caixa quente |
|---|---|---|---|---|---|
| `20260919T201405` | — | — | 0,27 / 0,29 / 0,035 m | 0,12 / 0,10 m | 0,5 cm |
| `20260919T202054` | — | — | 0,27 / 0,29 / 0,07 m | 0,12 / 0,10 m | 2,6 cm |
| `20260919T202507` | 0,37 m | 0,15 m | 0,27 / 0,29 / 0,08 m | 0,13 / 0,11 m | 0,9 cm |
| `20260919T202920` | 0,38 m | 0,15 m | 0,27 / 0,29 / 0,08 m | 0,11 / 0,11 m | 1,0 cm |
| `20260919T203333` | 0,36 m | 0,18 m | 0,27 / 0,28 / 0,08 m | 0,12 / 0,11 m | 0,3 cm |

Em todas: entrada lateral, duas janelas, barra vermelha, duas barras azuis,
quadro de tubos, varredura só para a frente (nunca a menos de 0,30 m do painel
da janela 2 depois de atravessá-la), cone solto sobre a caixa quente e pouso
confirmado pelo autopiloto. O pouso é no lugar: **o pouso de precisão na
plataforma móvel não faz parte deste circuito.**

Vale para Gazebo/SITL com localização `sitl_gps`. A menor margem do circuito é
o poste de trás do quadro de tubos (0,035–0,08 m).

## Pouso de precisão no fim do circuito (19/set/2026)

Perfil `sim_m3_circuit_land` ([ADR 0024](adr/0024-pouso-de-precisao-sobre-aruco-lateral.md)):
circuito completo e, depois do cone, pouso sobre o ArUco lateral mais próximo
(marcador de 0,80 m; tolerância do avaliador 0,20 m do centro).

| run | resultado | janela 1: folga embaixo / em cima | largura da varredura | cone à caixa quente | pouso |
|---|---|---|---|---|---|
| `20260919T210059` | PASS | 0,083 / 0,136 m | — | 0,5 cm | id 2, 8,9 cm |
| `20260919T211057` | PASS | 0,080 / 0,137 m | — | — | id 2, 8,8 cm |
| `20260919T211513` | não voou | — | — | — | autopiloto recusou armar (EKF do SITL) |
| `20260919T211621` | **FAIL** | **0,048** / 0,124 m | — | — | caiu ao sair da janela 1 |
| `20260919T212116` | PASS | 0,111 / 0,110 m | 2,36 m | 1,0 cm | id 2, 10,4 cm |
| `20260919T212518` | PASS | 0,106 / 0,107 m | 2,37 m | 0,8 cm | id 2, 1,9 cm |
| `20260919T212923` | PASS | 0,106 / 0,114 m | 0,38 m (achou cedo) | 0,6 cm | id 3, 2,5 cm |

Os três últimos são seguidos e já com `window_traverse.vertical_bias_m` 0,03
(o corpo com o cone fica abaixo da câmera: centrando a câmera sobravam ~0,08 m
embaixo, e os dois runs que caíram na janela 1 em 19/set tiveram 0,029 e
0,048 m) e `hotbox_seek.sweep_edge_margin_m` 0,30 (a varredura saía do círculo,
até ±1,9 m do eixo). A plataforma móvel (id 1) está na seção seguinte.

## Pouso na plataforma móvel do rulebook (20/set/2026)

Perfil `sim_m3_circuit_platform` ([ADR 0025](adr/0025-pouso-na-plataforma-movel.md)):
o mesmo circuito, e depois do cone a volta de ~9 m até a plataforma oficial
(ArUco id 1, prato de 0,80 m a 0,66 m do piso) **transladando a 0,1 m/s** (modo
1 do rulebook). O toque é medido contra a pose do prato na verdade do Gazebo,
1 s depois do corte de motores; PASS = em cima do prato e até 0,25 m do centro.

| run | resultado | toque ao centro do prato | o que aconteceu |
|---|---|---|---|
| `20260920T062505` | FAIL | 0,379 m, fora do prato | velocidade do alvo por diferença finita crua: 0,08 m/s num eixo em que o prato não anda |
| `20260920T063259` | FAIL (avaliador) | 0,111 m, em cima | pousou; o FAIL veio de um artefato do avaliador nas barras azuis, corrigido depois |
| `20260920T063828` | FAIL | 2,09 m | LAND do autopiloto sobre o prato andando: inclinou com motor ligado e saiu |
| `20260920T064510` | FAIL | 2,44 m | escudo vetou a descida a ~0,1 m do prato; desarme normal recusado em voo |
| `20260920T065348` | FAIL | 3,54 m | veto vertical do escudo zerou o comando inteiro por 3,5 s; pousou na borda e tombou |
| `20260920T070259` | PASS | 0,127 m | descida em rampa; LAND ficou 2,5 s parado antes do corte (os 12,5 cm são dele) |
| `20260920T070936` | PASS | **0,014 m** | corte direto em `land_height`, sem LAND |
| `20260920T071406` | PASS | 0,119 m | idem |
| `20260920T071844` | PASS | 0,026 m | idem |

| `20260920T075142` | **FAIL** | 0,046 m, em cima | pousou; o FAIL é do circuito: encostou no poste de trás dos tubos (−0,033 m) |
| `20260920T075530` | PASS | 0,079 m | já com o gate de pitch (prato que não arfa: não espera nada) |

`070936`–`071844` são três seguidos, sem alteração entre eles.

Perfil `sim_m3_circuit_platform_pitch`: o mesmo, com o prato **transladando e
arfando ±15°** (modo 2 do rulebook).

| run | resultado | toque ao centro do prato | o que aconteceu |
|---|---|---|---|
| `20260920T072246` | FAIL | 0,495 m | rastreio a 1 cm, mas prato a −9° no toque: quicou e capotou (roll 128°) |
| `20260920T072710` | FAIL | 0,771 m, fora do prato | idem |
| `20260920T073222` | PASS | 0,099 m | toque sincronizado com o prato nivelado (≈ 1°); meio período medido 3,98 s |
| `20260920T073659` | PASS | 0,061 m | idem |

Regressão do alvo fixo (`sim_m3_circuit_land`) depois destas mudanças:
`20260920T075956` PASS, 1,4 cm do ArUco lateral.

### Emboscada: esperar parado e deixar o prato vir

`precision_land.platform_strategy: ambush` ([ADR 0026](adr/0026-pouso-na-plataforma-por-emboscada.md)),
perfis `sim_m3_circuit_platform_ambush` (modo 1) e
`sim_m3_circuit_platform_pitch_ambush` (modo 2).

| run | modo | resultado | ao centro do prato | observação |
|---|---|---|---|---|
| `20260920T083202` | 1 | PASS | 0,073 m | escala do marcador 0,80 e idade da imagem não descontada |
| `20260920T083633` | 1 | PASS | 0,106 m | idem |
| `20260920T084226` | 2 | PASS | 0,055 m | idade descontada; prato a 0,3° no toque |
| `20260920T084640` | 2 | PASS | 0,074 m | idem |
| `20260920T085243` | 1 | PASS | 0,034 m | `marker_size_m` 0,64 (o quadrado que o detector mede) |
| `20260920T085654` | 2 | PASS | 0,088 m | idem |
| `20260920T091130` | 2 | PASS | 0,055 m | medido 10 s depois do corte |
| `20260920T091613` | 1 | PASS | 0,048 m | medido 10 s depois do corte |

Regressão da estratégia `follow` com a escala corrigida e a medida de 10 s:
`20260920T090137` (modo 1) PASS, 0,019 m; `20260920T090626` (modo 2) PASS,
0,118 m.

A partir de `20260920T090137` o avaliador mede a plataforma 10 s depois do corte
de motores (mais que um ciclo de pitch), não 1 s: pousar e escorregar para fora
não conta.

Poucos voos por modo: mostram que funciona, não medem taxa de sucesso. O poste
de trás do quadro de tubos continua sendo a menor margem do circuito.

## Missão 2: entrar na sala escura e sair (20/set/2026)

Perfil `sim_m2_room` ([ADR 0027](adr/0027-missao-2-sala-escura.md)): o
`room_inspect` leva o veículo até diante da parede da sala escura e pede a
travessia ao `window_traverse` (mesmo mecanismo da janela azul do percurso);
lá dentro afasta-se 1 m da parede, gira 180° no lugar, alinha-se de lado pela
janela acesa (`perception/bright_opening`) e sai. A contagem de bonecos está
pronta e desligada (`room_inspect.inspect: 0`).

| run | resultado | entrando: lateral / vertical | saindo: lateral / vertical | tempo lá dentro | o que aconteceu |
|---|---|---|---|---|---|
| `20260920T112547` | FAIL | 0,094 m / 0,032 m | 0,010 m / 0,023 m | 47,3 s | sem ver o vão claro por 8 s, saiu pela linha da entrada: só 1 cm de folga na saída |
| `20260920T113415` | FAIL | 0,117 m / 0,033 m | −0,102 m / −0,046 m | 29,8 s | pedaço do hall visto ao longe virou "janela a 4,7 m"; a saída foi empurrada contra a borda |
| `20260920T113843` | FAIL | 0,101 m / 0,041 m | 0,128 m / 0,025 m | 30,1 s | avaliador reprovou por folga do vão/parede/LED fora do esperado |
| `20260920T114251` | FAIL | — | — | — | `room_inspect` abortou: ESTOURO_ENTER (10 cm de viés vertical vetados pelo escudo no corredor) |
| `20260920T114706` | PASS | 0,108 m / 0,039 m | 0,122 m / 0,033 m | 38,8 s | entrou e saiu; LEDs acesos o tempo todo |
| `20260920T115039` | PASS | 0,104 m / 0,040 m | 0,086 m / 0,033 m | 32,7 s | entrou e saiu; LEDs acesos o tempo todo |
| `20260920T115349` | PASS | 0,092 m / 0,033 m | 0,093 m / 0,025 m | 50,6 s | entrou e saiu; LEDs acesos o tempo todo |

Três voos seguidos com a configuração final deram PASS de entrar e sair
(`20260920T114706`, `20260920T115039`, `20260920T115349`). Poucos voos:
mostram que funciona, não medem taxa de sucesso. Não validado: VIO dentro da
sala escura (todos os voos acima usaram `sitl_gps`); a contagem de bonecos
(pronta, desligada); e o encadeamento desta missão com a Missão 1 e a
Missão 3.

## Limites desta evidência

- cuVSLAM não foi validado na Jetson Orin Nano 8 GB;
- ZED SDK VIO não foi executado nesta máquina;
- o benchmark comparativo e o teste de carga completa na Jetson continuam
  pendentes;
- câmera inferior como terceira entrada do cuVSLAM ainda não foi configurada;
- câmera inferior simulada está saturada na iluminação atual;
- missão de competição permanece fora do fluxo ativo.

O próximo experimento multicâmera deve ficar em branch própria. Ele precisa de
frame óptico da câmera inferior, extrínseca calibrada, sincronismo com o par
estéreo e perfil separado, sem alterar o `sim_cuvslam` validado neste
checkpoint.
