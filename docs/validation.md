# Evidência de validação

Este documento registra o último checkpoint reproduzível. Resultados completos
continuam em `artifacts/runs/<id>/`, que é local e ignorado pelo Git.

## Checkpoint de 8 de setembro de 2026

O smoke test `20260908T001729.975973Z-smoke-sim_cuvslam` terminou com `PASS`,
sem checagens puladas e sem processos remanescentes. Ele validou no Ubuntu
22.04 x86_64:

- Gazebo Classic 11, ArduPilot SITL/AP_DDS e MicroXRCEAgent;
- imagens esquerda, direita e inferior, LiDAR 2D e rangefinder;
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
