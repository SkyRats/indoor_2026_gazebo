# ADR 0019 — Circuito da Missão 1 por bastões

**Status:** aceito para ensaio · **Data:** 13/set/2026

A Missão 1 do rulebook é um percurso: janela azul, barra vermelha por cima,
barras azuis por baixo, quadro de tubos a contornar e — no V4 — uma segunda
janela igual à primeira. Até aqui o repositório voava dois elos
(`window_traverse` → `bar_cross`). Este ADR fecha o circuito sem mudar o que
já funciona: cada elemento é um comportamento próprio, e o veículo passa de
um para o outro por **bastão** — condição lida no status do anterior, nunca
tempo, nunca posição presumida.

    window_traverse -> bar_cross -> bar_under -> obstacle_dodge -> window_traverse (rearmada)

## Decisões

**Um comportamento por elemento, política pura + adaptador ROS.** `bar_under`
e `obstacle_dodge` seguem o molde de `bar_cross`: a máquina de estados vive
num módulo sem `rclpy` (`*_policy.py`), testável sem ROS; o nó só declara
parâmetros, assina tópicos e publica. Todos propõem na mesma fonte
`precision` (prioridade 60) e só o `vehicle_command_bridge` comanda
(ADR 0002).

**Bastão = `done` + sem aborto + último estágio de trabalho concluído**
(`precision/handover.py`). Um comportamento que abortou fica parado propondo
zero e ninguém recebe o bastão: continuar o circuito a partir de uma manobra
que não terminou seria voar às cegas sobre o que deu errado.

**Quem entrega, cala (`handover`).** O `bar_cross` ganhou o mesmo `handover`
da janela: em `done` deixa de propor. Duas fontes `precision` são escolhidas
pelo carimbo mais novo; um fluxo de zeros do comportamento anterior
alternaria com as propostas do seguinte e cancelaria metade dos comandos
dele (ADR 0011). O perfil valida a cadeia: `launch.bar_under` exige
`bar_cross.handover`, `launch.obstacle_dodge` exige `bar_under.handover`.

**As barras são uma posição medida pela câmera; o LiDAR 2D só veta**
(revisão 2, 13/set). A primeira versão usava o plano do LiDAR para
*encontrar* a barra (corredor fechando a `standoff`, reabrindo na subida ou
na descida). Medido em seis voos, isso é uma moeda: o plano tem 2 cm, o
cilindro 5 cm, a altitude em odom deriva 10–20 cm ao longo do run, e a mesma
cota deu o plano 4 cm acima e abaixo do topo da vermelha (runs
20260913T051448 e 055453); a 0,5 m fora do eixo o corredor pegava o poste
(060204). Hoje o detector de barras publica, por barra, o **alcance pela
espessura aparente** (`range_geom_m = fy·D/espessura_px` — o diâmetro do
tubo é fixo no rulebook, só a altura muda; ±1 px são ±12 % a 2 m e o erro
encolhe de perto, ao contrário do estéreo, que dava +0,4–0,6 m nestes tubos),
o **rumo** e a **elevação** do centro em relação ao eixo óptico e o **centro
em `odom`**. Topo = centro + D/2 (vermelha), fundo = centro − D/2 (azul),
filtrados quadro a quadro.

- `bar_cross`: aproxima pelo alcance (rápido longe, devagar perto), centra a
  barra no quadro pelo rumo, sobe para `topo + folga` e libera com odom
  **e** câmera (barra abaixo do eixo por `elevation_margin`, ou
  `CLEARED_VISUAL` do tracker); segura a altitude durante o dwell para passar
  rente. Sem topo medido, sobe devagar só enquanto vê a barra.
- `bar_under`: a barra azul sairia do quadro na aproximação a 1,5 m de altura
  (run 052923: alcance congelado, passou por cima); por isso a aproximação
  **desce enquanto avança**, servando a elevação para o centro do quadro, e
  chega ao standoff com a câmera à altura da barra. Desce então para
  `fundo − folga` e libera com odom **e** câmera (barra acima do eixo).
  Piso próprio (`min_altitude`) antes do veto do escudo.
- LiDAR: `corridor()` só veta — algo mais perto que `standoff` na aproximação
  ou na passagem pára o veículo (e nomeia a cor pelo alcance geométrico).
  Varredura velha é neutra.

**Contornar, não atravessar.** O quadro de tubos é estrutura fina com vãos
que a câmera vê como aberturas que não cabem. Só o corredor do LiDAR
(`safety/corridor.py`, o mesmo do escudo) decide: para a `standoff`, escolhe
o lado com mais metros livres (empate cai para a esquerda, ensaio
repetível), anda de lado `sidestep` metros **medidos em odom**, só avança
com `clear_ahead` livre, contorna `pass_distance` segurando o deslocamento e
volta ao eixo capturado na parada — é esse eixo que deixa a janela seguinte
onde o `window_traverse` a espera.

**Rearme da janela pelo bastão do desvio.** O lock do `window_traverse` e do
`WindowTargetTracker` protege uma travessia contra troca de alvo; não é um
voto de que só existe uma janela. `dodge_handover_complete` rearma o
comportamento (`rearm()`: volta a `hover`, esquece alvo, segmento e
contagens; só `crossings` sobrevive) e libera o tracker (`release()`,
preservando `next_id` para que o id novo nunca colida com o antigo). As duas
ações são de borda — uma vez por bastão, porque o status `done` continua
chegando a 20 Hz.

**Arena.** Tubos em `IMAV/ObstacleRed` (cor do V4). Segunda janela = cópia
do painel de x = 2,5 em **x = 9,5** — não 8,5: a escada da janela alinha a
1,5 m do painel (ADR 0012) e em 8,5 esse ponto cairia dentro do quadro de
tubos. Em 9,5 o alinhamento acontece em 8,0, logo após o desvio, e o painel
fica antes da sala escura (x = 10).

## O que não muda

Escudo, arbitro, ponte, supervisor e a escada de estágios do ADR 0012.
`bar_classes` passa a `red,blue` só no perfil do circuito; o `bar_cross`
continua recusando a azul (`BARRA_AZUL`) e o `bar_under` recusa a vermelha.

## Como medir

`tools/fly_mission1.py` (perfil `sim_m1_gps_circuit`) arma, decola, habilita
os quatro comportamentos e espera cada bastão. A verdade do Gazebo é
entrada exclusiva do avaliador: folga vertical no plano da barra vermelha
(x = 4,0), folga sob as barras azuis (fundo em 0,775 m, x = 5,35…5,65),
margem lateral ao quadro (|y| − 0,55 − meio envelope em x = 7,0) e
travessia do vão azul da janela 2 (x = 9,48). Cada tentativa exige uma
simulação nova; o resultado deve ser acrescentado aqui com o run.

## Evidência

Testes unitários das políticas, dos bastões, do rearme e da arena
(`tests/unit/test_bar_under_policy.py`, `test_obstacle_dodge_policy.py`,
`test_mission1_handover.py`, `tests/worlds/test_arena_mission1.py`).

**Run `20260913T193400`** — primeiro circuito inteiro, em 147 s do arme ao
segundo `ATRAVESSOU_ODOM`, `crossings = 2`, pouso confirmado, nenhum aborto.
Medido na verdade do Gazebo: vermelha +29 cm por cima; azuis +8,6 cm sob a
barra e 35 cm do chão; janela 2 +8 cm lateral / +7 cm vertical; **tubos
−1,6 cm** — o veículo saiu a y = 0,97 com `sidestep` 0,90 e derivou para
0,70 durante o `pass` (odom dizia 0,81–0,86). `sidestep` passou a 1,10; o
voo que fecha o veredito ainda falta.

Antes disso, no mesmo dia: a busca da janela 2 rearmada partia da cota em que
o desvio entregou (1,0 m) e a 0,95 m do painel via a abertura cortada pelo
alto do quadro — 160 s de `PAIRANDO` (run 192629). A busca rearmada agora
sobe primeiro para a cota da travessia anterior (`SUBINDO_PARA_BUSCA`): a
janela seguinte é igual à primeira.

## Revisão 3 — a azul pelo que já tinha voado (13/set/2026)

Primeiro circuito com a cadeia de comando inteira (run `20260913T075635`,
depois da correção do eco próprio no LiDAR — ADR 0014): janela 1 em 67 s,
vermelha por cima e descida a 1,0 m em mais 28 s, e o `bar_under` abortou em
`PISO_SEM_LIBERAR`. O alcance geométrico da azul caiu de 0,96 m para 0,155 m
com a barra a 0,9 m: um blob azul de 103 px ganhou por ser "o mais próximo",
o fundo estimado desceu junto com o veículo, e a liberação visual (barra
acima do eixo) nunca veio.

O commit `7ca1516` da `main` passou por baixo das azuis três vezes seguidas
(`seek_blue → duck → under → recover`) e o que ele fazia diferente é o que
entra aqui:

1. **Borda só com estéreo validando.** Lá a borda de baixo só existia com
   `range_m` medido — isto é, com a espessura implícita pelo estéreo dentro
   da faixa do rulebook. Aqui `range_geom_m` (e o centro em odom) passa a
   ser publicado **só quando `range_m` existe** — ou, sem estéreo, quando a
   silhueta é a de uma barra: espessura ≤ `bar_geom_max_thickness_px`
   (64 px, 0,06 m a ≥ 0,30 m) e vão de meio quadro. O estéreo some abaixo de
   0,8 m numa barra horizontal (ADR 0016), e no run `20260913T203321` a
   vermelha a 0,8 m veio 25–43 px sem alcance: o `bar_cross`, cego, avançou
   1,5 m e raspou o tubo (topo do corpo 1,61 vs barra 1,57). O blob de
   103 px continua fora; a busca cega do `bar_cross` caiu para 0,5 m.
2. **A descida fecha por odom, confirmada parada.** `duck` chegava a
   `fundo − folga` em odom, segurava e avançava; não pedia à câmera, que de
   perto e por baixo já não vê a barra. A câmera só **veta** (barra ainda
   abaixo do eixo = contradição).
3. **Números que passaram:** `vertical_clearance` 0,20 (era 0,15 no perfil
   do circuito) e `under_distance` 1,50 (era 1,40).

Segunda linha de defesa, nas duas políticas: entre as barras plausíveis vale
a que **bate com a memória** (`MEMORY_M` = 0,3 m em odom); uma medida longe
só substitui a memória depois de `REPLACE_FRAMES` = 10 quadros seguidos —
que é o caso da memória errada (faixa do piso, run 070542) e precisa ser
substituída. "A mais próxima" sozinha era o que deixava o fantasma ganhar.

Instrumentação que faltou para ver isto sem adivinhar: `bars_detail` no
status da percepção (caixa, espessura, vão e alcance de cada barra
publicada, de todas as cores) e um quadro de `/perception/debug/image` a
cada 2 s em `flight/debug/`, com o mesmo relógio do rastro.

## Revisão 4 — o quadro de tubos atravessa-se, não se contorna (13/set/2026)

O rulebook V4 (4.4.1, Fig. 13b) diz "through a pipe passage", e o operador
confirmou: **pelo meio**. A figura, lida com cuidado, é um obstáculo em dois
planos: dois postes frontais a 1,0 m, uma travessa a 0,461 m, uma diagonal a
45° que sai de um poste a 0,922 m e sobe até o alto do outro, e um terceiro
poste, central, **1,0 m atrás** — três postes num plano para a câmera, dois
planos em profundidade. Feito para confundir.

`obstacle_dodge` saiu; entra `tube_pass`, com a **trajetória do operador**:
por cima da travessa, deslocado para a esquerda, ao lado do único poste de
trás. Três versões num dia, e os números que decidiram:

1. *Vão que caiba, pelo LiDAR* (run `20260913T200343`): achou o quadro e o
   poste de trás, alinhou a 0,25 m do centro — 0,40 m livres para 0,333 de
   envelope, 33 mm por lado — e 5 cm de deriva por odom fecharam o corredor
   no poste. Trinta e três milímetros não perdoam.
2. *A travessa como barra vermelha, pela câmera* (run `20260913T201747`):
   subclasse do `bar_cross` com diâmetro 0,10 e faixa 0,3..0,7. A câmera viu
   a travessa 1 vez a cada ~2 s, e o dataset
   `artifacts/datasets/travessa_tubos` (72 poses por teleporte, 0,5–1,8 m,
   câmera 0,2–0,6 m acima, ±0,3 m, guinada 12°) mediu por quê: **1 em 66
   quadros** (`bar_min_aspect` 247, `bar_min_span_px` 210,
   `bar_axis_vertical` 195). Tubo vermelho sobre tapete vermelho: travessa,
   postes, diagonal e piso viram um blob, como o operador previu.
3. **A que fica: o LiDAR mede o quadro, o rulebook dá a altura, a
   trajetória é uma diagonal.** `find_frame` reconhece o par de postes
   frontais a 1,0 m (os das janelas estão a 1,5 m) e o poste de trás;
   `pass_height` = 0,461 + 0,05 + 0,25 = 0,76 m pelo rangefinder — 0,17 m
   sobre a travessa e 0,21 m sob a diagonal no pior lado — porque a cota
   da travessa é fixa na figura, ao contrário das barras; cruza o plano
   frontal a `entry_offset` 0,10 m à esquerda do centro (0,18 m do poste) e
   deriva por odom até `exit_offset` 0,32 m no plano de trás (0,10 m do
   poste central). `safety_shield.radius` e os `corridor_radius` do
   circuito passaram a **0,17** (meio envelope).

**Run `20260913T205849` — PASS.** Circuito inteiro em 121 s do arme ao
segundo `ATRAVESSOU_ODOM`, pouso confirmado, nenhum aborto. Na verdade do
Gazebo: vermelha +19 cm por cima; azuis +19 cm sob a barra e 28 cm do chão;
tubos — poste frontal esquerdo +13 cm, poste de trás +9 cm, travessa
+18 cm, diagonal +28 cm; janela 2 +12 cm lateral, +17 cm vertical. Escudo:
25 vetos por corredor e 5 por vertical no voo inteiro (`chain_delivery`).
Os voos que faltaram, cada um com o que ensinou: 200343 (33 mm por lado não
perdoam), 201747 (tubo vermelho sobre tapete vermelho: 1 em 66 no dataset),
203850 (o filtro de ecos próprios não pode seguir o raio do corredor; o
rangefinder lê a travessa sob o nariz), 204725 (a deriva lateral tem de
terminar antes do poste), 205051 (o par de postes é reconhecido pela
distância entre eles, não pelo alinhamento em x; o veículo pode já estar
dentro do quadro quando o bastão chega).

**Run `20260913T213650` — PASS pela janela vermelha** (revisão 5): o
operador pediu a janela 2 pela vermelha (400 × 400, 1 pt contra 0,5 da
azul). `perception.window_colour_after_release: red` no perfil do circuito;
o tracker passa a querer a cor do perfil (`wanted`) e o rastreio de bordas
recebe a máscara **da cor do alvo** — com a azul fixa no código a vermelha
era adquirida e perdida no tick seguinte (`insufficient_nonparallel_edges`,
run 212928). Margens na verdade: vermelha +26 cm, azuis +16 cm sob a barra,
tubos +3 cm no poste frontal (a deriva começa 0,3 m antes do plano e passa
perto dele de propósito) e +15 cm no de trás, **janela vermelha +2,6 cm
lateral / +10 cm vertical** — dos 33 mm que ela deixa; repetido no run
`20260913T214057` (148 s, vermelha +1,1 cm lateral / +10 cm). Velocidades de
travessia reduzidas (janela 0,40, barras 0,30, tubos 0,25) para a entrega
não cair em cima do obstáculo seguinte; a busca da vermelha espera 3 s
parada antes de rastejar (run 212119 abortou em 1,4 s avançando).

Fica em aberto, com o dataset pronto para medi-lo: um detector de bordas
(Canny + Hough) para a travessa como par de bordas paralelas de espessura
conhecida e a diagonal a 45° como assinatura do quadro — onde a cor não
separa tubo de tapete, a borda separa.

Arena: `tube_front_l/r`, `tube_h_low`, `tube_diag`, `tube_back`; a janela 2
foi para **x = 10,0** — com o poste de trás em x = 8,0, o alinhamento a 1,5 m
do painel caía em cima dele. O avaliador mede a folga a cada tubo na verdade
(`tube_margins`) e exige as duas travessias de plano.
