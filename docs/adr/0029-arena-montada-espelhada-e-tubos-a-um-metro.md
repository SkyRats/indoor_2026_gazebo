# ADR 0029 — Arena montada: espelhada, e os tubos a 1,0 m das azuis

**Status:** aceito para ensaio · **Data:** 21/set/2026

A arena montada no local difere das figuras do Rulebook V5 em quatro pontos,
todos medidos pelo operador com trena na chegada (aproximados, ±0,1 m):

1. do segundo módulo de barras azuis ao par de postes frontais dos tubos há
   **~1,0 m**, não os 1,7 m da Fig. 7;
2. o quadro de tubos está **espelhado**: a diagonal nasce no poste esquerdo
   (0,922 m) e sobe até o alto do direito;
3. nos dois painéis do percurso o vão **azul está à esquerda** do eixo e o
   vermelho à direita — as janelas da sala escura não mudaram;
4. o painel 2 fica **~1,0 m** depois do último poste de PVC (era parâmetro, já
   valia 1,0), e há uma **rede ~0,8 m atrás da borda** do marcador de
   decolagem (1,2 m do centro).

## Decisões

**A arena continua gerada; as diferenças são chaves do config.**
`course.chain_mm.bluebar2_to_tube_front: 1000`, `tube.diagonal_high_side:
right`, `window_panel.blue_side: left` (espelha o painel inteiro em torno do
eixo; os nomes dos elementos não mudam) e `takeoff.back_net_from_centre_mm:
1200` (parede fina com visual e colisão, como todo elemento — o raycast
térmico exige o par). Voltar à figura é trocar quatro valores.

**Passa-se pelo lado do alto da diagonal (`tube_pass.pass_side`).** O lado
era fixo no código (esquerda). A entrada é centrada e a deriva lateral começa
0,15 m depois do plano frontal, com a cauda ainda sob a diagonal; derivando
para o lado do pé o teto desce junto. Com `pass_side: right` a trajetória é a
imagem no espelho da que já voou. Parâmetro público porque varia com o cenário
(invariante 5) — variou no dia.

**Com 1,0 m entre a azul e os tubos, alinha-se pela memória.** O
`standoff: 1.2` do circuito (19/set) ficava 0,2 m *antes* da segunda azul: a
aproximação entraria de ré nela, a 0,85 m de altura. O bastão agora chega a
~0,55 m do plano frontal, onde os postes estão a ±42°, fora do campo de visão
da estéreo (setor útil ±35°, ADR 0020). `standoff: 0.55`, `pass_distance:
1.85`, e o alinhamento usa o quadro **lembrado em odom** — mecanismo que já
existia (`remember`/`recall`). Para a memória existir:

- `post_ends` aceita grupos até `largura + diâmetro + tolerância`: por baixo
  das azuis a câmera está à altura da travessa (0,461 m), que une os dois
  postes num eco só; as duas pontas dele são os postes. Módulos de barra e
  painéis (1,5 m) continuam de fora.

**`bar_under` termina no meio do vão.** `under_clearance: 1.40` e
`under_distance: 2.00` no circuito (eram 1,60 e 2,20): no run
`20260920T123622` o `under` parou 0,63 m além da segunda azul — hoje seriam
0,37 m do plano dos tubos, à altura da travessa. O viés da estimativa nesse
run foi −0,03 m, não os −0,18 m de 14/set. E o veto `CAMINHO_FECHOU` deixou
de prender o estágio nos últimos centímetros: com o corpo já fora de baixo da
barra (`UNDER_SLACK_M` = 0,10 do fim), sobe (`PASSOU_CAMINHO_FECHADO`); antes
disso continua parado.

**O lado da janela azul muda três números.** `course_entry.right_m: 1.95`
(2,30 − 0,35; era 2,65), `tube_pass.recentre_offset` +0,35 no perfil azul e
−0,35 no vermelho, `hotbox_seek.circle_lateral_m: -0.35`.

**A rede não muda o voo.** `course_entry.back_m: 0.50` deixa 0,53 m do
envelope até ela; `test_the_net_behind_the_takeoff_is_there_to_be_hit` exige
≥ 0,40 m. A varredura só enxerga para a frente: nada protege um recuo maior.

**O avaliador media a diagonal contra o y errado.** `tube_margins` reusava
`y0` (eixo do percurso) para o pé da diagonal; a folga saía sempre ~1 m (1,02
no run `20260920T123622`) e nunca reprovaria. Corrigido. A primeira medida
real (run `20260921T063048`) deu o canto alto do corpo a ~0,09 m da diagonal
contra 0,26 m sobre a travessa, e `pass_height` do circuito foi de 0,85 para
**0,80**.

## Evidência

Testes: `test_tube_pass_policy.py` (postes unidos pela travessa, lado pelo
perfil, alinhamento pela memória a 0,55 m), `test_bar_under_policy.py`
(caminho fechado no fim de `under`), `test_arena_builder.py` e
`tests/worlds/test_arena_mission1.py` (cadeia, diagonal, rede).

Voos no simulador, com GUI, perfil `sim_m1_gps_circuit_blue` salvo indicação,
margens na verdade do Gazebo:

| run | arena | veredito | tubos: frente E/D · trás · travessa · diagonal | janela 2 lat/vert |
|---|---|---|---|---|
| `20260921T061954` | tubos a 1,0 m + diagonal espelhada | PASS | 0,29/0,27 · 0,12 · 0,26 · 0,12 | 0,12/0,12 |
| `20260921T063048` | + janelas trocadas, painel 2 a 1,0 m, rede | PASS | 0,25/0,28 · 0,08 · 0,26 · 0,09 | 0,13/0,12 |
| `20260921T063525` (`sim_m3_circuit`) | a mesma; `pass_height` ainda 0,85 (perfil editado sem `imav build`) | PASS | 0,26/0,29 · 0,10 · 0,26 · 0,10 | 0,13/0,12 |
| `20260921T063926` (`sim_m3_circuit`) | a mesma; `pass_height` 0,80 | PASS | 0,28/0,28 · 0,12 · 0,21 · 0,15 | 0,13/0,12 |

Os dois últimos incluem a Missão 3 (`--hotbox`): busca, centralização e
soltura com o cone a 0,03 m e a 0,01 m do centro da caixa quente — é o que
valida `circle_lateral_m: -0.35`. No último o `base_link` cruzou o plano
frontal a z = 0,845 m (0,896 com 0,85).

No primeiro, `under` terminou 0,43 m além da segunda azul (projetado: 0,40 +
deslize) e o `tube_pass` recebeu o quadro lembrado a 0,575 m — 0,57 m na
verdade. A margem "trás" do segundo (0,08) é o recuo de busca do
`window_traverse` diante da janela 2 (x = 5,69, y = +0,27: 0,115 m reais do
poste), não o `recentre`, que cruzou o eixo 0,41–0,53 m depois do poste.

## O que não foi medido

Nada disto voou na arena real. As quatro medidas do local são de trena, ±0,1
m. O perfil vermelho (`sim_m1_gps_circuit`) não foi voado nesta arena, nem os
perfis de pouso (`sim_m3_circuit_land`, plataforma) nem a Missão 2. Um voo por
configuração não mede repetibilidade.
