# ADR 0022 — Circuito na arena do Rulebook V5: entrada lateral, duas barras azuis e varredura do hot spot

**Status:** aceito, em validação de voo · **Data:** 19/set/2026
**Estende:** [ADR 0019](0019-circuito-da-missao-1-por-bastoes.md)
**Supera em parte:** [ADR 0021](0021-caixa-quente-por-visita-e-servo-visual-inferior.md) (a busca por visita a posições fixas)
**Depende de:** [rulebook_v5_arena.md](../rulebook_v5_arena.md)

## Contexto

O Rulebook V5 mudou a arena em quatro pontos que o circuito validado em
14/set não cobre: a decolagem foi para a passagem lateral esquerda (2,3 m ao
lado do eixo e só 0,5 m antes do painel 1); os módulos ficaram a 1,0 m um do
outro (antes 1,5 m); as duas barras azuis viraram dois módulos separados por
1,0 m; e as três caixas passaram a ser sorteadas num círculo de Ø3 m.

## Decisão

1. **`course_entry`**, comportamento novo e o primeiro do circuito: por
   odometria, leva o veículo da pose de decolagem até a linha da janela azul
   (2,65 m à direita) e 0,50 m para trás, a 1,0 m do painel, e **cala** ao
   terminar. No eixo do painel e a 0,8 m a janela ficava colada na borda do
   quadro, sem painel à direita, e a percepção rejeitava tudo
   (`window_side_support`). Quem voa habilita o `window_traverse` só depois.
2. **Luminária de entrada** no mundo: a face do painel 1 que o veículo vê só
   recebia luz ambiente e a moldura azul saía com V ≈ 61 contra o mínimo de 40
   do detector; a aquisição dependia de ruído.
3. **Distâncias do perfil de circuito para módulos a 1,0 m:**
   `window_traverse.align_distance` 1,0 (com 1,5 o veículo recuava até a rede),
   `blind_distance` 0,25, `bar_cross.standoff` 0,5 (com 0,8 recuava para dentro
   do painel 1), `over_distance` 0,7 e `vertical_clearance` 0,45.
4. **Duas barras azuis:** a percepção publica `raw_bars` (todas as barras do
   quadro; `bars` continua com uma por cor). Com `bar_under.required_bars: 2`
   o comportamento escolhe a azul **mais próxima**, só age depois de ver as
   duas juntas, **desce parado** e só avança já abaixo do fundo, terminando
   `under_clearance` depois da segunda. Avançar ao reconhecer levou o veículo
   contra a primeira azul duas vezes.
5. **Varredura do hot spot:** `hotbox_seek.search` troca a visita a três
   posições por um zigue-zague (`lawnmower`) sobre o círculo, com faixas
   transversais que avançam a partir da janela 2. A altura de busca sobe de
   0,60 para 1,20 m: a 0,60 m a caixa do V5 enche o quadro 32 × 32 da térmica,
   o fundo vira quente e o detector não acha região.
6. **Verdade do avaliador** sai da arena gerada para o run
   (`arena_builder.ground_truth` + `hotboxes.json`), não de constantes.

## Evidência e o que falta

Voado em 19/set/2026 (runs `20260919T18…`–`19…`): entrada (erro de 6 cm),
janela 1, barra vermelha por cima (folga real 0,41 m) e as duas azuis por
baixo. **Não validado:** tubos (`tube_pass` abortou em `approach`), janela 2,
varredura e soltura do cone; nenhum run completo passou nesta arena. O recuo
de 0,50 m deixa ~0,33 m entre o corpo e a rede da gaiola real.
