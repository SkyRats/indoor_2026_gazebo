# Benchmark de decisão VIO

O baseline inicial é ZED SDK VIO `GEN_3`; cuVSLAM release-3.2 é o candidato.
RTAB-Map StereoOdometry pode produzir uma linha histórica separada, mas não
participa da escolha final nem alimenta o ArduPilot.

Use o mesmo dataset, percurso, montagem, calibração, iluminação e perfil de
velocidade. Execute um provider por vez e confirme antes de cada run que há um
publisher em `/localization/odom`, uma autoridade `odom -> base_link` e uma
`external_nav_bridge`. O plano rastreável está em
`tests/vio/benchmark_plan.yaml`.

## Matriz mínima

Cada backend precisa de cinco repetições nos cenários nominal, movimento
rápido, pouca textura, pouca luz, oclusão temporária, vibração e carga completa.
A carga completa inclui depth da ZED, LiDAR, detector de vão, `safety_shield` e
gravação mínima de logs. Medir VIO isolada não permite concluir que há recursos
para o voo.

Registre em JSON, por provider:

- drift translacional e angular, erro de retorno ao ponto inicial;
- frequência e latência ponta a ponta p95;
- perdas de tracking e recuperação p95;
- CPU, GPU, RAM usada e margem mínima;
- temperatura máxima e eventos de throttling (`tegrastats`);
- maior salto entregue ao EKF3 e estabilidade prolongada;
- recursos restantes para depth e percepção;
- resultados por cenário, dataset, rota, commit, perfil e calibração.

`tools/vio_benchmark.py` valida os campos e aplica a regra sem promover nada
automaticamente:

```bash
python3 tools/vio_benchmark.py \
  --zed artifacts/bench/zed.json \
  --cuvslam artifacts/bench/cuvslam.json \
  --report artifacts/bench/decision.json
```

Código `0` significa que cuVSLAM satisfez todos os critérios; código `2`
mantém ZED SDK. Mesmo com código `0`, a mudança de `hardware_precision.yaml`
deve ser revisada e acompanhada dos artefatos.

## Regra de promoção

cuVSLAM só substitui ZED SDK em `hardware_precision` se tiver drift, erro de
retorno, perdas, recuperação e salto no EKF3 iguais ou menores; margem mínima
de RAM de 1 GiB; nenhum throttling; recursos suficientes para percepção; e
execução prolongada estável. Até existir essa evidência,
`hardware_precision` herda `hardware_zed_vio`.

Este repositório ainda não contém resultados da Jetson. A máquina de
desenvolvimento x86_64 possui Isaac ROS 3.2 e executou a integração simulada do
cuVSLAM, mas não possui ZED SDK nem reproduz a memória compartilhada, carga
térmica ou throttling da Orin Nano. Portanto, o resultado de simulação não
promove cuVSLAM para `hardware_precision`.

## Evidência disponível na simulação

O run `20260908T001729.975973Z-smoke-sim_cuvslam` passou todas as 19
checagens do smoke test: tracking cuVSLAM a 30,15 Hz, latência observada de
11 ms, odometria contínua, supervisor `NOMINAL`, publishers únicos de
`/localization/odom`, `odom -> base_link`, `/ap/tf` e `/ap/cmd_vel`, e nenhum
processo pertencente ao run após o encerramento. O relatório completo fica nos
artefatos locais do run e está resumido em [validation.md](validation.md).

Esse resultado usa somente a ZED Mini estéreo simulada e a IMU como entradas do
cuVSLAM. A câmera inferior foi confirmada como sensor saudável, mas não entrou
na estimação. Um experimento multicâmera deve usar perfil separado e repetir o
smoke test e o benchmark antes de qualquer promoção.
