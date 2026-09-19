# ADR 0022 — A arena segue o desenho cotado da competição e a caixa quente é achada varrendo o círculo

**Status:** aceito · **Data:** 14/set/2026
**Supera em parte:** [ADR 0021](0021-caixa-quente-por-visita-e-servo-visual-inferior.md) (a etapa `search`)
**Estende:** [ADR 0019](0019-circuito-da-missao-1-por-bastoes.md)

## Contexto

Até aqui a posição de cada obstáculo ao longo do percurso era uma
interpretação da vista superior do rulebook (janela 1 em x = 2,5 m, barra
vermelha 4,0, barras azuis a 0,30 m uma da outra em 5,5, quadro de tubos
7,0/8,0, janela 2 em 10,0, três caixas em fileira em 11,2). Em 14/set/2026
a equipe recebeu o desenho cotado da arena do dia (7 × 14 m, três faixas):

- plataforma de decolagem (ArUco 5×5 id 0) na faixa da esquerda, 0,8 m da
  borda; primeira janela a 1502,5 mm da borda;
- barra vermelha 1,0 m depois da janela; barra azul 1,0 m depois; outra
  barra azul 1,0 m depois — três quadros próprios;
- quadro de tubos 1,7 m depois da última azul, postes frontais a ~0,75 m um
  do outro, poste de trás 1,0 m atrás;
- segunda janela 1,0 m depois do quadro;
- três caixas em posições aleatórias dentro de um círculo virtual de 3 m de
  diâmetro centrado 1,5 m depois da segunda janela;
- sala escura e turbina no fundo; plataforma de pouso (ArUco id 1) na faixa
  da direita.

Duas consequências para a autonomia: o circuito ficou bem mais apertado (1 m
entre módulos onde havia 1,5) e a Missão 3 não tem mais posição esperada de
caixa para visitar.

## Decisão

1. **A arena do simulador segue o desenho cotado**, com o drone continuando
   a nascer no corredor central, na origem. A janela 1 fica em x = 1,5 m
   (a distância que a plataforma real tem até a janela, medida ao longo do
   percurso, é 0,7 m — mas ela está 2,7 m ao lado; o trecho lateral vira
   folga longitudinal até que o pouso de precisão nos ArUco laterais entre
   no circuito). Daí em diante tudo é 1:1: vermelha 2,5, azuis 3,5 e 4,5,
   tubos 6,2/7,2 com postes a 0,75 m, janela 2 em 8,2, círculo das caixas
   centrado em 9,7 com raio 1,5, sala 11,5..14,0, turbina na parede de 14.
   A arena ganha 1,5 m de comprimento (x de −1,5 a 14,0) — a folga atrás da
   plataforma.
2. **`hotbox_seek.search` varre o círculo** em faixas transversais
   (serpentina) a `sweep_spacing_m` = 0,50 m, menor que os 0,64 m que o
   quadro térmico de 32 × 32 px cobre a 0,60 m de altura; cada corda é
   esticada em meio espaçamento para cobrir a borda. Começa pela faixa mais
   próxima e deixa as de trás (o bastão chega já dentro do círculo) por
   último. O streak em trânsito continua valendo, então a caixa é adquirida
   no caminho, não nas pontas. Os parâmetros `box_ahead_m`,
   `row_lateral_m`, `box_spacing_m` e `boxes` saem
   (`circle_ahead_m`, `circle_lateral_m`, `circle_radius_m`,
   `sweep_spacing_m` entram; tabela em `docs/migration.md`). A
   centralização por servo visual e a guarda de soltura não mudam.
3. **A verdade dos scripts de voo lê o SDF.** `fly_mission1.HOTBOX` vem da
   caixa marcada `_hot` em `imav2026_arena/model.sdf`, não de um número
   copiado — mover a caixa no SDF não pode deixar o relatório mentindo.

## O que foi preciso mudar para o circuito fechar (24 runs em 14/set)

A arena cotada aperta tudo: 1 m entre módulos, dois quadros azuis a 1 m um
do outro, tubos com postes a 0,75 m. O circuito só voltou a fechar (run
`20260914T235617`, PASS, cone a (0,000, −0,001) m do centro da caixa) com:

- **Corpo de 0,25 m** no modelo (`imav_iris_small`, caixa de colisão 0,20 +
  hélices), altura do drone real com o cone; `vehicle.envelope_height` 0,25
  e `tube_pass.pass_height` 0,85. As azuis a 0,40 m foram ensaiadas e
  descartadas pela equipe: com esse corpo não há folga por baixo; ficam a
  0,80 m.
- **Barra vermelha logo depois da janela 1** (0,55 m): a busca não conta o
  embalo da travessia, não rasteja com a varredura fechada, e o portão
  `perception.bar_geom_max_thickness_px` sobe para 96 (a barra de perto tem
  50-60 px e a estéreo não a mede). A subida fecha por **odom + varredura**
  quando a câmera perde a barra de perto: a faixa da varredura tem a altura
  do envelope e abre quando o corpo passa do topo (`scan_clearance`).
- **Duas azuis a 1 m** e tracker azul de alvo único: o `bar_under` começa
  parado (`OBSERVE_HOLD_S`), só avança e desce depois de ter visto
  `bars_required` (2) barras distintas em odom, troca para a mais próxima
  quando ela insiste (`NEARER_FRAMES`), usa a **varredura** como distância
  quando ela discorda da câmera (`nearer_by_scan`, com memória em odom) e
  desce de onde está quando a barra está a menos de standoff+slow_distance
  (`DESCER_DAQUI`); o fim da passagem por baixo é limitado por
  `under_distance`. `perception.bar_standoff_m` cai para 0,15 (o chão logo
  atrás de uma barra baixa vista de cima não está 0,5 m além dela).
- **Tubos a 0,75 m**: entrada centrada (`entry_offset` 0), deriva para a
  saída só **depois** do plano frontal (`DRIFT_START_M`/`DRIFT_END_M`), e o
  `recentre` entrega na linha da janela 2 (`recentre_offset` ±0,35) e a
  1,55 m (`exit_height`).
- **Janela 2 a 1 m do poste de trás**: `align_distance` 1,0 e, rearmada sem
  detecção, a busca **recua** até `search_retreat_m` (0,40) para trazer o
  painel ao quadro (de 0,65 m a câmera só vê a moldura).
- Avanço dos comportamentos de barra com **amortecimento** pela velocidade
  medida (`FORWARD_DAMPING`), a pedido do operador (movimento subamortecido).
- Sem recuo depois da vermelha (`exit_back_m` 0, existe como opção).

## Consequências

- `bar_under.under_clearance` 0,90 → 1,60 m e `under_distance` 1,50 →
  2,20 m: a segunda azul está 1,0 m atrás da primeira, não 0,30.
- `tube_pass.entry_offset` 0,10 → 0,05 m: com os postes a 0,75 m a borda
  interna fica a 0,325 do centro; 0,05 deixa 0,125 m de folga (0,10 deixava
  0,075, e o P lateral já errou 6 cm).
- As distâncias entre módulos caíram para 1 m: janela → barra, barra →
  azul, tubos → janela 2. Os `standoff` de 0,80 m dos comportamentos agora
  ficam no rastro do módulo anterior; a validação é voando o circuito
  (`fly_mission1.py --hotbox`), com os números no relatório de cada run.
- O ensaio isolado (`sim_m3_seek`) nasce em x = 8,62 e usa
  `circle_ahead_m` = 1,1.
- Pendente: plataformas de decolagem e pouso nas faixas laterais e o pouso
  de precisão (ArUco id 0 e id 1), que mudam onde o circuito começa e
  termina.
