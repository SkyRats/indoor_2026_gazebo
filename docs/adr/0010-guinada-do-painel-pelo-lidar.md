# ADR 0010 — Guinada do painel pelo LiDAR 2D

**Status:** superado em parte pelo [ADR 0020](0020-varredura-pela-profundidade-estereo.md)
(13/set/2026: o LiDAR queimou; a reta continua, ajustada sobre a faixa da
profundidade estéreo, sem ser evidência independente) · **Data:** 12/set/2026
**Estende:** [ADR 0009](0009-busca-por-profundidade-antes-da-cor.md)

## Decisão

A orientação da passagem deixa de sair da câmera. Ela passa a sair da reta
que o LiDAR 2D corta na parede, combinada com a suposição de que o painel é
construído a prumo. A câmera continua entregando tudo o mais: a abertura, a
extensão vertical, a classe de cor e a distância.

## Por que

Aproximando-se de frente — que é a única forma de atravessar — a câmera **não
tem baseline angular** para a rotação em torno do eixo vertical. O
quadrilátero continua um retângulo, os pontos de fuga vão para o infinito, e
1 a 2 px de ruído de canto viram graus. Medido: 16° de erro de normal com um
único candidato IPPE sobrevivente. Não é a ambiguidade planar escolhendo o
ramo errado; é observabilidade, e nenhuma escolha melhor de estimador
monocular conserta isso.

O LiDAR mede alcance ao longo de uma reta longa atravessando a mesma parede, e
a guinada de uma parede é exatamente o que uma reta longa determina bem.

| estimador da guinada | erro medido |
|---|---|
| IPPE sobre os 4 cantos | 16° |
| plano RANSAC do painel, por profundidade | 2,8–7,4° |
| **reta RANSAC do LiDAR** | **0,14°** |

A precisão vem da geometria, não de um simulador limpo: ruído sobre extensão
sobre raiz de n dá `0,010 / 0,8 / √69 = 0,09°`, e o resíduo medido de 10,6 mm
bate com o ruído de 0,01 m declarado no perfil.

## Como as medidas se dividem

| grandeza | de onde vem | por quê |
|---|---|---|
| guinada do painel | LiDAR | a câmera de frente não a observa |
| distância | PnP, tamanho aparente | 13,5 mm medidos, melhor que o plano |
| centro lateral e vertical | PnP | o LiDAR é um plano só |
| extensão vertical do vão | câmera | idem |
| classe vermelha/azul | câmera | pontuação: 1 pt contra 0,5 pt |
| inclinação fora da vertical | **suposta zero** | painel a prumo, por construção |

`pose_source` diz qual caminho produziu a orientação publicada:
`lidar_panel`, `panel_plane_orientation` ou `ippe`. Um consumidor não deve
adivinhar.

## Os dois testes que o LiDAR precisa

1. **Frescor** (`lidar_max_age`) — um scan velho carrega a guinada de uma
   parede da qual o veículo já virou.
2. **Coerência com a visão** (`lidar_max_disagreement_deg`) — sem isto o
   RANSAC prefere a parede do corredor, que é muito mais longa e corre na
   direção do olhar. Medido: 15 m de extensão contra 1,5 m do painel real.

O portão que seleciona quais ecos olhar (`lidar_plane_tolerance`) é
deliberadamente frouxo, porque o plano da visão erra vários graus e um portão
apertado descartaria as pontas da parede — que são justamente os ecos que
carregam o ângulo.

## Sem referência de gravidade

A primeira versão construía o plano a partir da reta do LiDAR **e da
vertical**, e a vertical só podia vir do `odom`. Isso amarrou a orientação ao
VIO: uma medição deu 0,91° e a repetição deu 5,87°, porque entre as duas o
cuVSLAM degradou. Erro de desenho, não de bancada.

O plano contém a reta, então a normal só pode ser perpendicular a ela.
Removendo da normal da visão a componente ao longo da reta sobra exatamente a
rotação que a câmera observa, e o LiDAR fornece a que ela não observa. Nenhuma
referência externa entra, e o erro da visão na direção medida pelo LiDAR não
sobrevive — há teste para isso.

## Resultado

Veredito do avaliador passou de `FAIL` para **`PASS`**. Erro de normal médio
de 18,27° para **1,7°**, reprodutível em medições repetidas (1,76° e 1,71°).
A translação não mudou — 13,5 mm na azul, 56,3 mm na vermelha —, porque não é
ela que vem do LiDAR.

## Limites

Um plano de varredura só. Não diz nada sobre a altura do vão nem sobre o
painel sair da vertical, e só funciona com o drone na altura da janela — o
que é a condição para atravessá-la, então na prática não restringe.

**Depende de o drone real ter este LiDAR.** Ele está no modelo, no perfil e
no `frames.launch.py`, e nada disso prova o hardware. Sem ele, o caminho é
`panel_plane_orientation`, que o código já escolhe sozinho, com 2,8–7,4°.

A extensão de 15 m que a janela vermelha ainda reporta em `span_m` é
suspeita: o ângulo sai certo e o teste de coerência aprova, mas o conjunto de
inliers inclui ecos distantes que provavelmente não são o painel.
`off_plane_deg` é publicado para que isso seja observável antes de virar
problema.
