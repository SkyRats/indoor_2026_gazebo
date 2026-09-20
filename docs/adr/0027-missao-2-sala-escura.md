# ADR 0027 — Missão 2: entrar na sala escura e sair (a contagem fica para depois)

**Status:** aceito para entrar e sair, com voos de evidência; contagem
desligada · **Data:** 20/set/2026
**Estende:** [ADR 0019](0019-circuito-da-missao-1-por-bastoes.md), [ADR 0008](0008-percepcao-rgbd-de-passagens.md), [ADR 0023](0023-arena-gerada-do-rulebook-v5-e-entrada-lateral.md)

## Contexto

Rulebook V5 4.4.3: uma sala escura de 2,5 m de lado, com duas janelas na parede
da frente (azul, a maior; vermelha). Entrar vale 1 pt pela azul e 2 pela
vermelha, e sair o mesmo. Lá dentro há bonecos a contar (`Ba = 3·contados/reais`;
contar a mais zera).

Decisões da equipe em 20/set/2026, nesta ordem:

1. LEDs no drone, acionados pelo GPIO da Jetson.
2. **Entrar na sala exatamente como na janela azul do percurso.**
3. **Primeiro entrar e sair; a contagem depois.** O receio, procedente: dentro
   da sala a ZED só vê preto, e sem GPS o VIO não tem o que rastrear.

## Decisão

1. **Quem atravessa o vão é o `window_traverse`**, o mesmo das janelas do
   percurso, com os mesmos ajustes. `room_inspect` (novo, no molde dos demais:
   propõe, nunca comanda) leva o veículo por odometria até diante da parede da
   sala e **pede** a travessia (`handover.room_crossing_requested`: estágio
   `enter`). Por esse pedido, uma única vez, o `window_traverse` se rearma e a
   percepção libera o tracker de janela para o vão **azul** — como já fazem pelo
   bastão dos tubos para a janela 2. `room_inspect` fica calado enquanto espera e
   reassume quando `crossings` aumenta. Só por odometria o veículo chegou 0,32 m
   ao lado do vão (2° de rumo em 9 m) e raspou na parede (run `20260920T102924`).
2. **Vão de interior escuro: exceção confinada ao ADR 0008.** A percepção de
   passagens recusa, de propósito, buraco sem profundidade medida ("ausência de
   leitura não é prova de vão"). A sala escura é exatamente isso: preto, sem
   textura, e a estéreo ainda devolve ruído ali, parte dele no plano da parede —
   o vão de ~21 000 px virava pedaços de 30 a 1 700 px (run `20260920T111152`).
   Depois do pedido da sala, e só depois, pixel **escuro** (maior canal < 40 —
   não luminância: a moldura azul tem luminância ~29) conta como "atrás", e um
   buraco escuro em 80 % da área vale como vão (`DARK_INTERIOR`), que o tracker
   só aceita quando liberado para a sala. Nas janelas do percurso a regra do
   ADR 0008 continua inteira; há testes dos dois lados.
3. **O `/scan` não serve para achar o vão.** Ele é o eco mais próximo numa faixa
   da altura do envelope mais margens (0,49 m), tão alta quanto o vão (0,50 m):
   mostra parede contínua (run `20260920T104449`). Pela mesma razão o escudo só
   deixa cruzar com o `base_link` no centro do vão — com 10 cm a mais de viés
   vertical ele vetou o corredor até o estouro (run `20260920T114251`).
4. **Lá dentro, o mínimo por odometria.** `window_traverse` entrega a ~0,35 m da
   parede; dali o veículo avança até `inside_m` (1,0 m), para a janela caber no
   quadro, e **gira 180° no lugar**. Sem passeio: no escuro o VIO não tem o que
   rastrear; de frente para a parede, o hall iluminado aparece pelo vão e volta a
   haver textura.
5. **Saída guiada pela janela acesa, não por odometria.** Por dentro não há
   moldura nem profundidade; há o contrário, o único retângulo claro da imagem.
   `perception/bright_opening` o acha na câmera frontal; a largura conhecida
   (0,60 m) dá a distância, e o centro dá o erro lateral. O veículo se alinha de
   lado (`realign`) e sai corrigindo enquanto a janela couber no quadro, na mesma
   altura em que entrou. Só vale um retângulo com a proporção do vão e a uma
   distância em que ele pode estar: pedaços do hall vistos ao longe saíram como
   "janela a 4,7 m" e empurraram o veículo contra a borda (run
   `20260920T113415`). Sem ver o vão por 8 s, sai pela linha da entrada — que,
   sozinha, custou 10 cm em 47 s e deixou 1 cm de folga (run `20260920T112547`).
6. **LED de outro nó.** `room_inspect` repete `/room_light/command` a cada tick;
   o dono do LED publica `/room_light/status`. No drone real, GPIO da Jetson com
   falha segura (apaga sem comando por 1 s); no simulador, a câmera simulada.
7. **Contagem: pronta, desligada** (`room_inspect.inspect: 0`). Existem a câmera
   inferior com a escuridão e o feixe do LED refeitos na imagem
   (`imav_sim/dark_room_camera`: o Gazebo Classic não escurece o interior), o
   detector clássico de bonecos atrás de uma interface (`baby_detection`), a
   junção por posição com viés para contar a menos, a tela
   (`tools/show_baby_count.py`) e os bonecos e camas gerados por execução. Nos
   dois voos com inspeção a contagem **não** bateu (2 de 3; 4 de 2): a projeção
   das detecções no piso ainda não foi conferida.
8. **Avaliador** `tools/fly_room.py`, perfil `sim_m2_room` (voo só da Missão 2):
   habilita o `window_traverse` quando a sala pede a travessia; PASS exige folga
   positiva do corpo no vão nas duas travessias, distância às paredes lá dentro e
   LEDs acesos só da entrada à saída. `--require-count` acrescenta a contagem.

## Evidência

Voos do perfil `sim_m2_room` (`artifacts/runs/<run>/flight/report.json`), do
pedido de travessia pelo `room_inspect` em diante (runs anteriores, sem esse
mecanismo, estão nas decisões acima):

| run | resultado | entrando: lateral / vertical | saindo: lateral / vertical | tempo lá dentro | o que aconteceu |
|---|---|---|---|---|---|
| `20260920T112547` | FAIL | 0,094 m / 0,032 m | 0,010 m / 0,023 m | 47,3 s | sem ver o vão claro por 8 s, saiu pela linha da entrada: só 1 cm de folga na saída |
| `20260920T113415` | FAIL | 0,117 m / 0,033 m | −0,102 m / −0,046 m | 29,8 s | pedaço do hall visto ao longe virou "janela a 4,7 m"; a saída foi empurrada contra a borda |
| `20260920T113843` | FAIL | 0,101 m / 0,041 m | 0,128 m / 0,025 m | 30,1 s | avaliador reprovou por folga do vão/parede/LED fora do esperado |
| `20260920T114251` | FAIL | — | — | — | `room_inspect` abortou: ESTOURO_ENTER (10 cm de viés vertical vetados pelo escudo no corredor) |
| `20260920T114706` | PASS | 0,108 m / 0,039 m | 0,122 m / 0,033 m | 38,8 s | entrou e saiu; LEDs acesos o tempo todo |
| `20260920T115039` | PASS | 0,104 m / 0,040 m | 0,086 m / 0,033 m | 32,7 s | entrou e saiu; LEDs acesos o tempo todo |
| `20260920T115349` | PASS | 0,092 m / 0,033 m | 0,093 m / 0,025 m | 50,6 s | entrou e saiu; LEDs acesos o tempo todo |

Com a configuração final (pedido de travessia pelo `room_inspect`, exceção
`DARK_INTERIOR` confinada a esse pedido, saída alinhada pela janela acesa),
três voos seguidos deram PASS de entrar e sair — `20260920T114706`,
`20260920T115039` e `20260920T115349`, folga positiva no vão nas duas
travessias em todos. Poucos voos: mostram que funciona, não medem taxa de
sucesso.

## Consequências e limites

- **Folga vertical de 2,5–4 cm** no vão da sala do simulador: 0,50 m de altura
  para um corpo de 0,25 m que pende 0,226 m abaixo do `base_link`, cruzando com o
  `base_link` no centro (item 3). Nas janelas do percurso o mesmo ajuste dá
  ~11 cm; a diferença não foi explicada. O rulebook cota o vão azul da sala em
  600 × 600.
- **VIO dentro da sala não foi testado.** Tudo aqui voou com `sitl_gps`, e o
  simulador nem escurece o que a câmera frontal vê lá dentro. Recomendação de
  hardware: apontar parte dos LEDs **para a frente**, para onde a ZED olha — com
  a parede iluminada o VIO tem textura. O giro de 180° no escuro leva ~11 s.
- Não encadeado ainda com as Missões 1 e 3 nem com o pouso de precisão.
- O nó de GPIO dos LEDs e o ensaio de bancada estão no repositório do drone
  real; o resto não foi portado.
