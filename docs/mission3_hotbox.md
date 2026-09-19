# Missão 3 — caixa quente e cone

As três caixas (550 × 360 × 150 mm) são sorteadas a cada execução dentro de
um círculo de Ø3 m, centrado 1,5 m depois do segundo painel de janelas
([rulebook_v5_arena.md](rulebook_v5_arena.md)); a semente e as posições ficam
em `<run_dir>/models/imav2026_arena/hotboxes.json`. A caixa quente não tem
cor ou material RGB diferente das demais. Somente o backend radiométrico do
simulador conhece a marca privada do SDF e a converte em uma imagem
`/thermal/image_raw` `32FC1`, em graus Celsius. A autonomia consome apenas
essa imagem.

> O circuito completo e a busca descritos abaixo foram validados na arena
> antiga (fileira fixa de caixas em x = 11,2 m). Na arena do V5 ainda não
> foram voados; ver as pendências em `rulebook_v5_arena.md`.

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
`hotbox_seek` ([ADR 0021](adr/0021-caixa-quente-por-visita-e-servo-visual-inferior.md)):
recebe o bastão da segunda travessia, visita as três posições esperadas das
caixas a 0,60 m de altura (a câmera real tem 32 × 32 px: a essa altura o
quadro cobre uma caixa só), para 1 s sobre cada uma lendo o detector e
centraliza por servo visual a que acender. A guarda continua sendo quem
solta.

```bash
export DISPLAY=:0 XAUTHORITY=/run/user/1000/gdm/Xauthority
rtk ./tools/imav sim --profile sim_m3_circuit --gui true
# noutro terminal, com o mesmo ambiente (source <(./tools/imav env)):
rtk python3 tools/fly_mission1.py --run-dir <run> --altitude 1.37 --hotbox
# opcional, para acompanhar: ZED com as inferências de janela e barra,
# profundidade da percepção e as duas câmeras inferiores (RGB e térmica)
rtk rviz2 -d src/imav_autonomy/rviz/circuit.rviz --ros-args -p use_sim_time:=true
```

Validação de 14/set (HEAD 4f00891, três runs seguidos com rviz aberto):
20260914T210015, 20260914T210353 e 20260914T210706, todos PASS com cone a
no máximo 1,5 cm do centro da caixa 2 (offsets (0,015, −0,003),
(−0,005, 0,013) e (0,003, −0,001) m) e pouso confirmado.

O relatório ganha a seção `hotbox`: onde o cone parou pela verdade do
Gazebo e se caiu dentro do topo da caixa 2 (|x − 11,2| ≤ 0,198 m,
|y| ≤ 0,139 m).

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

Ressalva: nos runs do circuito (20260914T170511, 20260914T182005) a térmica
já via a caixa a 1,5 m ao sair da janela 2 e `search` foi pulado — este
ensaio existe para exercer a visita por odom, a 0,60 m.
