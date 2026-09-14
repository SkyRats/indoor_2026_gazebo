# Benchmark de decisão VIO

O baseline inicial é ZED SDK VIO `GEN_3`; cuVSLAM release-3.2 é o candidato.
RTAB-Map StereoOdometry pode produzir uma linha histórica separada, mas não
participa da escolha final nem alimenta o ArduPilot.

## Experimento de três câmeras no Gazebo

O perfil `sim_cuvslam_3cam` acrescenta a câmera inferior mono ao par estéreo
frontal. O benchmark principal mantém `num_cameras: 3`,
`min_num_images: 3` e fusão IMU para provar que as três imagens participaram
de cada ciclo. Uma variante com `min_num_images: 2` tolera atraso de uma
câmera, mas não permite atribuir uma eventual melhora à câmera inferior. O
perfil `sim_cuvslam` de duas câmeras permanece como referência.

Execute a pilha com um `DISPLAY` válido para usar o driver gráfico da máquina.
A GUI abaixo é opcional; o servidor também usa a GPU sem `gzclient`:

```bash
./tools/imav sim --profile sim_cuvslam_3cam --gui true
```

Durante um trecho sem colisão, execute em outro terminal:

```bash
./tools/imav benchmark cuvslam --duration 30
```

O smoke formal do perfil também pode usar a GUI:

```bash
./tools/imav test smoke --profile sim_cuvslam_3cam --gui true
```

O relatório fica em `artifacts/runs/<run-id>/cuvslam_quality.json`. A medição
usa `CameraInfo`, e não cópias das imagens completas, para não alterar a carga
que está sendo medida.

O alvo de cadência vem do perfil resolvido: 30 Hz em `sim_cuvslam`. O `PASS`
exige ao menos 95% desse alvo nas câmeras utilizadas, no backend, na odometria
canônica e em `/ap/tf`, tanto pelo relógio real quanto pelos carimbos. Também
exige amostras suficientes para cobrir toda a janela e carimbos estritamente
crescentes. A tolerância de medição não altera os limites de segurança do
supervisor. Os gaps máximos são informados separadamente; o veredito não
garante cadência sem interrupções.

### Validação de 30 Hz na RTX 3060 Laptop — 11/set/2026

Run `20260911T235348.048967Z-sim-sim_cuvslam`, Ubuntu/ROS 2 Humble, Gazebo
Classic 11.10.2, duas câmeras frontais de 640×480, `gui: false`, renderização
NVIDIA pelo `DISPLAY=:0`. O código cuVSLAM foi recompilado em worktree
próprio a partir de `564f703`, pois o checkout principal estava na `main`
legacy e seu overlay continha links para fontes ausentes.

Em 60,006 segundos, com o veículo desarmado e parado:

| fluxo | taxa real | taxa dos carimbos | maior gap real |
|---|---:|---:|---:|
| backend cuVSLAM | 30,75 Hz | 30,75 Hz | 72,02 ms |
| `/localization/odom` | 30,77 Hz | 30,77 Hz | 71,65 ms |
| `/ap/tf` | 30,76 Hz | 30,77 Hz | 71,53 ms |

Tracking válido em 100% das 1.845 amostras, sincronismo frontal dentro de
5 ms em 99,95%, nenhum carimbo repetido ou regressivo nos três fluxos de
odometria. A câmera inferior roda a 15 Hz neste perfil e não participa do
cuVSLAM. O relatório `cuvslam_quality.json` passou; o verificador de integração
aplicado à mesma execução passou todas as 19 checagens, incluindo publishers
únicos, TF recente e supervisor `NOMINAL`. Os 230 testes unitários passaram.

Esta medição valida a taxa média em repouso nesta máquina. Não valida voo,
precisão em movimento, três câmeras ou uma periodicidade rígida de 33,3 ms.

### Evidência inicial nesta RTX 4050

Run `20260908T234007.555016Z-sim-sim_cuvslam_3cam`, com GUI, três imagens
obrigatórias e câmeras a 640 x 480 configuradas para 30 Hz:

- câmeras: 27,44 a 27,62 Hz;
- odometria do backend: 27,61 Hz;
- tracking: 100% em 818 amostras;
- callback cuVSLAM: média 2,04 ms, p95 3,83 ms;
- sincronismo esquerda/direita dentro de 5 ms: 99,87%;
- sincronismo esquerda/inferior dentro de 5 ms: 99,34%;
- amostra de GPU: 8%, 526 MiB totais; processo cuVSLAM: 446 MiB.

O percurso manual desse run mediu 10,53 m, mas houve uma colisão com a parede.
Por isso, os valores brutos de erro translacional RMSE de 0,37 m, erro final de
0,69 m e erro angular médio de 7,67 graus foram excluídos da comparação de
precisão. A cadência, o sincronismo e o tracking acima continuam válidos como
evidência operacional. Além da colisão, sem reproduzir o mesmo percurso no
perfil de duas câmeras não é possível medir o ganho ou a perda causada pela
câmera inferior. O `PASS` emitido por `tools/imav benchmark cuvslam` cobre
somente saúde do pipeline, frequência, tracking e sincronismo das três câmeras.

No teste anterior com Xvfb e `LIBGL_ALWAYS_SOFTWARE=1`, os tópicos crus caíram
para cerca de 4,7 Hz. Isso mede o custo do renderer por software, não o limite
do cuVSLAM nem da RTX.

O smoke formal com GUI do run
`20260908T235629.740583Z-smoke-sim_cuvslam_3cam` passou todas as 19 checagens,
com tracking a 23,27 Hz e latência observada de 49 ms durante a partida. Ele
confirmou publishers únicos de odometria, TF, `/ap/tf` e `/ap/cmd_vel`,
supervisor `NOMINAL`, nenhuma dependência de `/rtabmap/odom` e nenhum processo
do run restante após o encerramento.

### Sonda controlada de contato

Foi aplicada a mesma mudança de estado do modelo, terminando sobre o poste da
janela, nos perfis de duas e três câmeras. No run de duas câmeras
`20260909T001508.681796Z-sim-sim_cuvslam`, o backend continuou declarando
`TRACKING`, mas alternou entre poses com saltos de 1,04 m, 1,78 m, 2,62 m e
1,61 m. A ponte rejeitou todos esses saltos e entrou em `HOLD`.

No run de três câmeras
`20260909T002511.194394Z-sim-sim_cuvslam_3cam`, o mesmo estímulo não produziu
salto durante os 50 segundos observados. Uma janela posterior de 30 segundos
teve 100% de tracking, odometria a 26,79 Hz, sincronismo acima de 99,6% e erro
estacionário RMSE de 9 mm. Esse resultado sugere que a câmera inferior mantém
referências quando o par frontal perde a cena, mas uma única injeção de estado
não substitui ensaios repetidos com colisões físicas e o mesmo percurso.

### Percurso manual comparado ao ground truth

O run `20260910T015129.602318Z-sim-sim_cuvslam_3cam` mediu durante 60 segundos,
com GUI e três câmeras obrigatórias, a odometria do backend contra a pose real
de `iris_imav` em `/model_states`. As trajetórias foram alinhadas pela pose
inicial para não confundir origens diferentes com drift. O percurso real teve
36,79 m; o erro translacional teve RMSE de 2,38 cm, máximo de 10,72 cm e terminou
em 4,67 cm. O erro final normalizado pela distância foi 0,127%, ou 1,27 mm/m, e
o erro angular médio foi 0,118 grau.

O tracking permaneceu válido em 100% das 1.786 amostras. Câmeras e odometria
ficaram entre 29,80 e 29,90 Hz; os olhos frontais tiveram 100% das amostras
dentro de 5 ms e a câmera inferior, 99,83%. Houve, porém, gaps máximos raros de
300 a 334 ms nas câmeras e 202 ms na odometria, apesar do p95 de 36 a 37 ms.
Portanto, o resultado é evidência de baixo erro nesse percurso, não prova de
cadência sem interrupções.

O `PASS` desse relatório tem escopo `runtime_pipeline_only`. Uma única execução
manual não demonstra que três câmeras superam duas: a comparação de precisão
exige ao menos cinco repetições de cada configuração no mesmo percurso e sob a
mesma iluminação, velocidade e carga computacional.

Use o mesmo dataset, percurso, montagem, calibração, iluminação e perfil de
velocidade. Execute um provider por vez e confirme antes de cada run que há um
publisher em `/localization/odom`, uma autoridade `odom -> base_link` e uma
`external_nav_bridge`. O plano rastreável está em
`tests/vio/benchmark_plan.yaml`.

## Matriz mínima

Cada backend precisa de cinco repetições nos cenários nominal, movimento
rápido, pouca textura, pouca luz, oclusão temporária, vibração e carga completa.
A carga completa inclui depth da ZED, `depth_scan`, detector de vão, `safety_shield` e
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
