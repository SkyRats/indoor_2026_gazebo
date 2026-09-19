# Missão 3 — caixa quente e cone

As três caixas ficam em posições aleatórias dentro de um círculo virtual de
3 m de diâmetro centrado 1,5 m depois da segunda janela (centro em
`x = 9,7 m`, [ADR 0022](adr/0022-arena-cotada-e-varredura-do-circulo-das-caixas.md));
no simulador estão espalhadas dentro dele. A
caixa quente não tem cor ou material RGB diferente das demais. Somente o
backend radiométrico do simulador conhece a marca privada do SDF e a converte
em uma imagem `/thermal/image_raw` `32FC1`, em graus Celsius. A autonomia
consome apenas essa imagem.

O detector publica `/perception/hot_boxes`. A guarda `hotbox_release` chama
`/payload/release` apenas quando todas estas condições permanecem verdadeiras:

- estado global `NOMINAL` recente;
- exatamente uma região quente recente;
- centro da região dentro de 8% de meio quadro;
- rangefinder entre 0,50 e 1,50 m;
- condições mantidas continuamente por 0,50 s;
- atuador em `ARMED`.

Qualquer condição ausente ou velha impede a soltura. No Gazebo, o plugin
desprende a junta fixa e o cone cai pela física. No hardware, um backend do
servo deverá oferecer o mesmo contrato `/payload/release` + `/payload/status`;
pinagem, PWM e posições do servo ainda dependem da escolha e medição do
conjunto real.

## Executar

Em um terminal:

```bash
cd indoor_2026_gazebo
source install/setup.bash
export ROS_DOMAIN_ID=77
./tools/imav sim --profile sim_m3_hotbox --gui true
```

Em outro terminal, usando o mesmo domínio:

```bash
cd indoor_2026_gazebo
source install/setup.bash
export ROS_DOMAIN_ID=77
ros2 topic echo /perception/hot_boxes
ros2 topic echo /autonomy/hotbox/status
```

Para testar somente o atuador em bancada, ignorando deliberadamente a guarda
de centralização e altura:

```bash
ros2 service call /payload/release std_srvs/srv/Trigger '{}'
```

Esse último comando não deve ser usado como lógica da missão.

## Circuito completo (Missão 1 + Missão 3)

Quem leva o drone da janela 2 até a caixa quente é o comportamento
`hotbox_seek` ([ADR 0021](adr/0021-caixa-quente-por-visita-e-servo-visual-inferior.md),
[ADR 0022](adr/0022-arena-cotada-e-varredura-do-circulo-das-caixas.md)):
recebe o bastão da segunda travessia, varre o círculo das caixas em faixas
transversais a 0,50 m, a 0,60 m de altura (a câmera real tem 32 × 32 px: a
essa altura o quadro cobre 0,64 m no chão), e centraliza por servo visual a
que acender. A guarda continua sendo quem solta.

```bash
export DISPLAY=:0 XAUTHORITY=/run/user/1000/gdm/Xauthority
rtk ./tools/imav sim --profile sim_m3_circuit --gui true
# noutro terminal, com o mesmo ambiente (source <(./tools/imav env)):
rtk python3 tools/fly_mission1.py --run-dir <run> --altitude 1.37 --hotbox
# opcional, para acompanhar: ZED com as inferências de janela e barra,
# profundidade da percepção e as duas câmeras inferiores (RGB e térmica)
rtk rviz2 -d src/imav_autonomy/rviz/circuit.rviz --ros-args -p use_sim_time:=true
```

Validação da arena anterior, 14/set (HEAD 4f00891, caixas em fileira em
x = 11,2, três runs seguidos com rviz aberto): 20260914T210015,
20260914T210353 e 20260914T210706, todos PASS com cone a no máximo 1,5 cm
do centro da caixa 2 e pouso confirmado.

Validação na arena cotada (ADR 0022), 14/set: run `20260914T235617`, PASS
no circuito inteiro — vermelha (folga 0,155 m), azuis (folga sob a barra
0,142 m), tubos (margem 0,027 m, na diagonal), janela 2 (lateral 0,058 m,
vertical 0,106 m), varredura do círculo com três pontas frias antes de
adquirir a caixa quente e cone a (0,000, −0,001) m do centro dela; pouso
confirmado. O run anterior (`20260914T233938`) fechou o circuito com o cone
a (−0,009, −0,024) m mas reprovou pela margem lateral nos tubos (−0,077 m),
corrigida pela deriva só depois do plano frontal.

O relatório ganha a seção `hotbox`: onde o cone parou pela verdade do
Gazebo e se caiu dentro do topo da caixa quente (|Δx| ≤ 0,198 m,
|Δy| ≤ 0,139 m em relação ao centro da caixa marcada `_hot` no SDF).

## Missão 3 isolada

Para ensaiar só a Missão 3, sem voar a Missão 1 antes: o perfil
`sim_m3_seek` sobe o mundo `imav2026_hotbox.world` (o veículo nasce 0,42 m
depois do plano da janela 2, olhando +X) e liga
`hotbox_seek.require_baton: false`, que dispensa o bastão da segunda
travessia e deixa `search` começar assim que o comportamento é habilitado.

```bash
export DISPLAY=:0 XAUTHORITY=/run/user/1000/gdm/Xauthority
rtk ./tools/imav sim --profile sim_m3_seek --gui true
# noutro terminal, source <(./tools/imav env):
rtk python3 tools/fly_hotbox.py --run-dir <run> --altitude 0.8
```

Ressalva: nos runs do circuito da arena anterior (20260914T170511,
20260914T182005) a térmica já via a caixa a 1,5 m ao sair da janela 2 e
`search` foi pulado — este ensaio existe para exercer a varredura por odom,
a 0,60 m.
