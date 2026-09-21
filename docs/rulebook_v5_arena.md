# Arena do Rulebook V5

A arena da simulação segue o [Rulebook V5](Rulebook_IMAV2026_v5.pdf)
(Fig. 7 p.14, Fig. 13/14 p.19–20, Fig. 17 p.24). Ela não é mais escrita à
mão: `imav_sim.arena_builder` gera `models/imav2026_arena/model.sdf` a partir
de `src/imav_sim/config/imav2026_arena.yaml`, em milímetros. Para mudar a
arena, edite o config (posições e dimensões) ou o gerador (construção) —
nunca o SDF.

## Frames

Frame da figura: origem no canto inferior esquerdo da vista de topo, `Xf`
para a direita, `Yf` para cima. Piso `Xf 0..7000`, `Yf 0..14000`, gaiola de
4000 mm.

Frame do mundo, igual ao que o resto da pilha assume: origem no centro da
plataforma de decolagem, `+X` no sentido do percurso, `+Y` para a esquerda.

```text
x = (Yf - takeoff.yf_mm) / 1000
y = (takeoff.xf_mm - Xf) / 1000
```

## Cadeia do percurso

A cota "1502,5" da Fig. 7 é a distância **longitudinal** da borda inferior
até o painel de janelas 1, não a largura de uma faixa do piso.

| módulo | incremento (mm) | Yf (mm) | x no mundo (m) |
|---|---|---|---|
| painel de janelas 1 | 1502,5 | 1502,5 | 0,5025 |
| barra vermelha | +1000 | 2502,5 | 1,5025 |
| barra azul 1 | +1000 | 3502,5 | 2,5025 |
| barra azul 2 | +1000 | 4502,5 | 3,5025 |
| tubos, plano frontal | +1000 (medido no local; a Fig. 7 cota 1700) | 5502,5 | 4,5025 |
| tubos, poste de trás | +1000 | 6502,5 | 5,5025 |
| painel de janelas 2 | +1000 (não cotado; medido no local) | 7502,5 | 6,5025 |
| centro do círculo do hot spot | +1500 | 9002,5 | 8,0025 |

**Arena montada, 21/set/2026.** Quatro diferenças em relação às figuras,
medidas no local e levadas ao `imav2026_arena.yaml`
([ADR 0029](adr/0029-arena-montada-espelhada-e-tubos-a-um-metro.md)):
os tubos ficam a ~1,0 m da segunda barra azul (não 1,7); a diagonal do quadro
de tubos está espelhada — nasce no poste esquerdo e sobe para o direito
(`tube.diagonal_high_side: right`); nos dois painéis do percurso o vão azul
fica à **esquerda** do eixo e o vermelho à direita (`window_panel.blue_side:
left`; as janelas da sala escura não mudaram); e há uma rede ~0,8 m atrás da
borda do marcador de decolagem, 1,2 m do centro dele
(`takeoff.back_net_from_centre_mm`).

O eixo do percurso fica em `Xf = 3500`, isto é, `y = -2,3 m`: a decolagem
(`Xf = 1200`) está na passagem lateral esquerda, 2,3 m ao lado do percurso e
só 0,5 m antes do painel 1. A plataforma de pouso fica em `(0; -4,5)`. A sala
escura ocupa `x 10,5..13,0`, `y -1,3..1,2`.

As duas barras azuis são dois módulos separados por 1 m, cada um com seu par
de postes (antes eram duas barras a 0,3 m num par só).

## Hot spot

Círculo virtual de Ø3000 mm. Três caixas de 550 × 360 × 150 mm (base de
470 mm; modeladas como caixa sólida), com o lado de 550 atravessado ao
percurso, inteiramente dentro do círculo, sem sobreposição
(`hotspot.min_gap_mm`) e a pelo menos `hotspot.window2_keepout_mm` do plano
do painel 2. Posições e caixa quente saem de uma semente:

- o `model.sdf` versionado é a saída para `hotspot.seed`; um teste garante
  que ele é igual ao que o gerador produz;
- cada execução gera a arena de novo em `<run_dir>/models/imav2026_arena/`,
  com `sim_arena.hotbox_seed` (0 sorteia uma semente nova), e grava semente e
  posições em `hotboxes.json`. A câmera térmica simulada lê esse mesmo SDF.

## O que o rulebook não cota

Tudo isto é parâmetro do config, com o valor escolhido e o motivo ao lado:
`Yf` da decolagem, larguras e comprimento das três faixas florais, distância
tubos → painel 2, zona livre depois do painel 2, posição e id dos dois ArUcos
do fim das passagens laterais (ids 2 e 3, fixos no chão por enquanto) e a
colocação dos objetos da Missão 4.

## Estado do voo

O circuito completo (Missão 1 + Missão 3, sem pouso de precisão) passa nesta
arena: cinco execuções seguidas em 19/set/2026, em
[validation.md](validation.md). A lógica de voo é a do
[ADR 0022](adr/0022-arena-cotada-e-varredura-do-circulo-das-caixas.md); o que
esta arena acrescentou está no
[ADR 0023](adr/0023-arena-gerada-do-rulebook-v5-e-entrada-lateral.md).

Continua marcado `xfail` estrito em `test_arena_mission1.py` o teste da escada
de 1,5 m da janela 2: o painel 2 fica a ~1,0 m dos tubos, e a solução adotada
foi alinhar a 1,0 m e recuar para ver (`search_retreat_m`), não mover o painel.
