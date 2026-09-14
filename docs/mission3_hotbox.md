# Missão 3 — caixa quente e cone

As três caixas ficam em `x = 11,2 m`, depois dos dois painéis de janelas. A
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
