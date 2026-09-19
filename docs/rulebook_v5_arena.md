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
| tubos, plano frontal | +1700 | 6202,5 | 5,2025 |
| tubos, poste de trás | +1000 | 7202,5 | 6,2025 |
| painel de janelas 2 | +1000 (não cotado) | 8202,5 | 7,2025 |
| centro do círculo do hot spot | +1500 | 9702,5 | 8,7025 |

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

## Pendências no voo

A arena mudou antes dos comportamentos. Ficam marcados como `xfail` estrito,
com o motivo, até a etapa de voo resolver:

- `test_arena_mission1.py`: o painel 2 está a ~1,0 m dos tubos e a escada de
  alinhamento da janela usa 1,5 m;
- `test_hotbox_seek_policy.py`: a 0,60 m a caixa do V5 enche o quadro 32 × 32
  da térmica e o detector não encontra região; `hotbox_seek.search_height`
  precisa subir.

Além disso, nada do circuito foi voado nesta arena: falta o trecho da
decolagem até o início do percurso, o reajuste dos comportamentos para
módulos a 1 m, a busca da caixa quente em área e a verdade do avaliador
(`tools/fly_mission1.py` ainda tem as posições antigas).
