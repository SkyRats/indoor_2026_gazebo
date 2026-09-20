# ADR 0028 — Carga da pilha: medir antes, cortar o que não faz nada

**Status:** aceito, com medição antes e depois e voos de conferência · **Data:** 20/set/2026
**Altera:** [ADR 0013](0013-gps-sitl-para-isolar-o-voo.md) (o observador cuVSLAM passa a ser opcional)

## Contexto

Pedido da equipe: deixar o repositório mais leve **sem comprometer as missões**.
A primeira ideia foi acelerar o Python (Numba). Antes de mexer, mediu-se: `top`
por processo durante um voo completo do circuito (M1 + M3 + pouso de precisão,
perfil `sim_m3_circuit_land`, run `20260920T121040`, PASS), em % de um núcleo,
numa máquina de 16 núcleos que estava a ~78 %.

| consumidor | CPU | o que é |
|---|---|---|
| `gzserver` + `gzclient` | 158 + 58 | o simulador (C++) |
| `stereo_depth` | 130 | casamento estéreo do OpenCV (C++); só existe no simulador |
| ~12 nós de comportamento **ociosos** | 20–28 cada, ~300 somados | não calculam nada |
| `component_container` | 75 | cuVSLAM rodando como observador |
| `health_supervisor` | 71 | alto demais para um supervisor |
| `window_rgbd` | 53 | numpy/OpenCV, já vetorizado |

Nada disso é laço numérico em Python: Numba não tinha o que acelerar, e traria
uma dependência pesada e tempo de compilação na subida de cada nó.

O custo dos nós ociosos é o do próprio `rclpy`: cada despertar do executor
custa da ordem de 1 ms de Python, e cada nó acordava ~180 vezes por segundo —
mais da metade por causa do `/clock` a 100 Hz, que todo nó com `use_sim_time`
assina.

## Decisão

Uma mudança por vez, e um voo do circuito depois de cada conjunto.

1. **`/clock` a 50 Hz** (`sim.clock_hz`, era 100). Passo de 20 ms, bem abaixo das
   tolerâncias de carimbo dos nós (50 ms); as câmeras publicam a ≤ 30 Hz e a
   cadeia de comando a 20 Hz. O mínimo do schema desceu de 60 para 20.
2. **O supervisor prova que a câmera vive pelo `camera_info`, não pela imagem.**
   Ele já lia só o carimbo (CDR cru, desde 14/set), mas ainda **recebia** três
   fluxos de 640×480 — ~80 MB/s copiados para o Python. O `camera_info` sai do
   mesmo driver, no mesmo ciclo, com o mesmo carimbo, e tem poucas centenas de
   bytes. A prova fica registrada sob o nome do tópico da imagem, que é o que os
   perfis e o relatório de saúde conhecem. O que se perde: um defeito em que o
   driver publique `camera_info` e não a imagem — que os nós de percepção, donos
   de cada imagem, já acusam como `STALE`.
3. **cuVSLAM observador opcional** (`launch.vio_observer`, padrão `false`). Com
   `localization_provider: sitl_gps` ele rodava sempre (ADR 0013), publicando
   `/localization/observer/odom`, que nenhum nó consome. Quem quiser comparar
   VIO contra o GPS do SITL liga no perfil.

Não feito, de propósito:

- **Juntar nós em menos processos.** Com `rclpy` eles disputariam o mesmo GIL, e
  a invariante "um nó sobe de um lugar só" existe para que uma falha derrube um
  comportamento, não a cadeia.
- **Baratear o `stereo_depth`** (taxa, resolução, casador): é o maior nó nosso,
  mas mexe no que a percepção e o escudo enxergam; pede voos de conferência
  próprios. E só existe no simulador — no drone real a profundidade vem da ZED.
- **Numba.** Ver contexto.

## Evidência

Mesmo método nas duas medidas: `top -b -d 10`, cinco amostras no meio do voo do
circuito completo (`sim_m3_circuit_land`), % de um núcleo.

| processo | antes (`20260920T121040`) | depois (`20260920T122434`) |
|---|---|---|
| pilha inteira (simulador + nós) | **1076** | **714** (−34 %) |
| `component_container` (cuVSLAM observador) | 74,8 | 0 |
| `health_supervisor` | 70,8 | 46,2 |
| `gzserver` / `gzclient` | 158,3 / 58,5 | 123,5 / 34,0 |
| `stereo_depth` | 129,8 | 108,7 |
| nó de comportamento ocioso (`bar_cross`, `bar_under`, `tube_pass`, `precision_land`…) | ~28 | ~19 |
| `static_transform_publisher` (todos) | 19,7 | 2,2 |

As missões, depois das três mudanças, sem nenhum outro ajuste:

| run | perfil | resultado |
|---|---|---|
| `20260920T122434` | `sim_m3_circuit_land` (M1 + M3 + pouso no ArUco) | PASS, pouso a 2,2 cm |
| `20260920T122822` | `sim_m3_circuit_platform_pitch_ambush` (prato transladando e arfando) | PASS, 6,5 cm |
| `20260920T123334` | `sim_m2_room` (entrar e sair da sala escura) | PASS |
| `20260920T123622` | `sim_m3_circuit_land` | PASS, pouso a 1,6 cm |

O voo de referência, antes das mudanças (`20260920T121040`), também foi PASS, com
pouso a 2,2 cm. Poucos voos: mostram que nada quebrou, não medem taxa de
sucesso.

## Consequências e limites

- O ganho medido é o do **simulador neste PC**. Dos três itens, só o 2 existe no
  drone real (o `/clock` e o observador são do simulador); lá o que pesa é outro
  e precisa da sua própria medição na Jetson.
- A medição de "depois" foi feita sem Chrome nem RViz abertos, e a de "antes"
  com eles (~140 % de um núcleo): isso alivia também o Gazebo, por contenção. A
  comparação nó a nó (28 → 19 %) não depende disso.
- `health_supervisor` ainda gasta ~46 %: assina `/clock`, odometria, TF e mais
  uma dezena de tópicos num executor Python. É o próximo candidato.
- Fora do repositório: fechar navegador e RViz durante os voos devolve mais de um
  núcleo inteiro.
