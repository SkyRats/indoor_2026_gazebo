# ADR 0013 — GPS no SITL para isolar o voo

**Status:** aceito para ensaio · **Data:** 12/set/2026

Por solicitação do usuário, o provider `sitl_gps` isola o controle do cuVSLAM.
É rejeitado em hardware e em mapping. O EKF usa GPS para posição/velocidade
horizontal, bússola para yaw e mantém o telêmetro vertical do ensaio anterior.
`VISO_TYPE=0` e ausência do `external_nav_bridge` impedem realimentação da
estimativa do AP para ele mesmo. O perfil visual normal não muda.

`sitl_gps_reference` combina `/ap/pose/filtered`, `/ap/twist/filtered` e
`/ap/navsat`, preserva o carimbo da pose e publica somente o backend canônico.
O adapter continua sendo o único produtor de `odom -> base_link` e odometria
canônica. O cuVSLAM continua rodando em `/localization/observer/odom`, sem TF.
Sua covariância/tracking não decidem saúde do voo neste perfil.

O AP desta revisão rotula pose e velocidade como `base_link`, mas fornece
posição e velocidade linear em ENU relativo a home; a velocidade é convertida
para corpo ao construir Odometry. Não usar ground truth do Gazebo como entrada.
O GPS deve ter fix e covariância conhecida e recente. A covariância GPS é um
proxy conservador de posição, **não a covariância do EKF**; a incerteza angular
é uma hipótese explícita de ensaio. O SITL publicou 0,09 m² de covariância
GPS; os limites existentes foram mantidos, sem relaxar o perfil cuVSLAM.

`BRD_RTC_TYPES=0` impede que o fix GPS troque os carimbos DDS pelo epoch UTC.
AP_DDS continua usando o relógio do SITL. Esse relógio **não** é o `/clock`
do Gazebo: os dois derivam lentamente um do outro (ver evidência abaixo). O
`sitl_gps_reference` estima o desvio pelo mínimo recente de
`/clock − carimbo` (a latência de transporte em localhost nunca é negativa),
publica o Odometry com o carimbo compensado e expõe o valor medido em
`/localization/backend/status` (`clock_offset_s`). A diferença de relógios
não é escondida — é medida e publicada; latência real continua sendo
rejeitada pelos mesmos limites.

O perfil GPS habilita `vehicle_command_bridge.invert_body_y` para o AP_DDS
`cbe0c39`: `AP_DDS_ExternalControl.cpp` envia `(x,y,-z)` a `body_to_earth`
(FRD), sem inverter Y de FLU. A compensação fica somente na saída da ponte;
propostas, limites e avaliadores continuam em FLU. O perfil visual/hardware
mantém o comportamento anterior até verificar a revisão de firmware usada.

O supervisor exige a referência AP válida; deixa de exigir apenas os tópicos
ExternalNav que intencionalmente não existem nesse perfil. Frescor, LiDAR,
failsafes, comandos vencidos e publisher único continuam obrigatórios.
Uma queda do processo observador ainda pode encerrar a pilha pela política de
processos críticos; perda de tracking visual não deve bloquear o voo GPS.

Resultados com GPS não validam autonomia indoor nem precisão centimétrica.
O primeiro ensaio volta a ser decolagem/pairado/pouso, com medidas independentes
do Gazebo, antes de liberar alinhamento e aproximação.

## Evidência inicial

Run `20260912T052626.999433Z-sim-sim_m1_gps_hover`, domínio ROS 74:
decolagem/pairado/pouso PASS; 20 s de observação, Z médio 1,594 m, variação
vertical 0,046 m e excursão lateral máxima 0,148 m. Saúde NOMINAL durante o
voo; nenhum publisher `/ap/tf`; parâmetros GPS, VISO e RTC lidos de volta por
MAVLink. A excursão lateral não autoriza travessia da janela azul.
O relatório e a série temporal estão em `flight/` desse run.

Run `20260912T053231.741415Z-sim-sim_m1_gps_align`: alinhamento FAIL por timeout
de 60 s, com pouso/desarme confirmados. Das 1125 amostras de alinhamento,
1125 tinham saúde NOMINAL e 57,4% tinham janela válida. Foram 479 amostras
`JANELA_PERDIDA`; o último ponto medido antes de pousar foi
`(0,511; -0,257; 1,574) m` no Gazebo, ainda antes do ponto de 1,5 m.
Houve avanço e correção lateral no sentido esperado após a compensação de Y.
Não foram executadas aproximação a 0,6 m nem travessia: falta continuidade de
percepção para aprovar a etapa anterior. A suíte terminou com 294 testes PASS.

O operador posteriormente autorizou uma tentativa completa. O perfil
`sim_m1_gps_full_attempt` e a opção `--attempt-all` dispensam apenas a prova
prévia em runs separados. Não pulam estados nem removem vetos. O resultado da
tentativa deve ser acrescentado aqui com o run correspondente.

Run `20260913T033431.829909Z-sim-sim_m1_gps_full_attempt`, domínio 75,
`--attempt-all`: FAIL por `timeout aguardando estagio traverse`, e a causa não
foi a janela. Medido no relógio da simulação, `/ap/pose/filtered`,
`/ap/twist/filtered` e `/ap/navsat` chegavam nas taxas normais (27,8 / 5 / 2
Hz) com carimbo cada vez mais atrasado em relação ao `/clock`: 0 ms no
arranque, ~197 ms aos 7,6 min, 530 ms aos 14 min — deriva de ~0,04 %, não
latência. Aos 200 ms o `odometry_adapter` (`max_latency`) passou a rejeitar a
referência e deixou de publicar `odom -> base_link`; aos 500 ms o próprio
`sitl_gps_reference` (`timeout`) calou. Sem TF, `window_rgbd` fica em
`WAITING_TF`, o supervisor vai a HOLD e o comportamento pára — parecia
percepção travada. Os ensaios anteriores (20–60 s) nunca chegaram perto do
limite; o smoke test (300 s) também não. A compensação descrita acima veio
desse run.

A odometria observadora cuVSLAM e a referência ENU/home do AP têm origens
diferentes. Não sobrepor sua point cloud à TF GPS nem comparar poses absolutas
sem estimar a transformação entre as referências; a cloud não é entrada do
controle deste ensaio.
