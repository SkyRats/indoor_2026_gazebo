# ADR 0016 — A barra é achada pela cor e medida pelo que está em volta

**Status:** aceito · **Data:** 12/set/2026
**Estende:** [ADR 0009](0009-busca-por-profundidade-antes-da-cor.md), que continua
valendo para vãos · **Habilita:** a travessia por cima da barra vermelha da Missão 1

## Problema

O ADR 0009 procura passagem começando pela **superfície próxima** e exige um
anel próximo em volta do buraco. Esse portão (`surround_near_ratio`) foi
escrito de propósito para **rejeitar barra**: uma barra não tem superfície em
volta.

Medido no dataset `artifacts/datasets/barra`, 22 quadros anotados: o detector
de vão acha **0**, derrubados em `surround_near_ratio` e `min_opening_area_px`.
Isso não é um limiar mal escolhido. É a pergunta invertida.

## O fato do sensor que manda no desenho

Antes de qualquer limiar, uma limitação física. A ZED Mini tem baseline
**horizontal**, e a barra é **horizontal**: ao longo do próprio eixo ela não
tem gradiente, então o SGBM não tem o que casar. Mediana da profundidade
dentro da caixa anotada, por distância:

| distância | 0,4 m | 0,6 m | 0,8 m | 1,0 m | 1,3 m |
|---|---|---|---|---|---|
| esperado | 0,40 | 0,60 | 0,80 | 1,00 | 1,30 |
| mediana medida | 6,32 | 6,72 | 6,72 | 6,86 | 2,88 |

A mediana lê o **fundo que vaza entre** os pixels da barra. Os pixels da barra
existem, mas são minoria próxima: o **percentil 10** devolve 0,78 / 0,97 /
1,26 para 0,80 / 1,00 / 1,30 — e nada abaixo de 0,8 m, quando as pontas saem
do quadro e não sobra âncora nenhuma para a agregação do SGBM.

Os **postes verticais** aparecem limpos no mesmo depth. A assimetria é do
sensor, não da cena.

## Decisão

**A busca começa na cor.** É o caso simétrico do vão: janela tem profundidade
forte e cor só na moldura; barra tem cor forte e profundidade pobre. Cada
sensor onde ele é forte — o mesmo critério do ADR 0009, aplicado ao contrário.

**A prova de que é barra vem da profundidade em volta, não da dela.** O que
qualifica a faixa é o degrau **para baixo**: há espaço medido sob ela. O
carpete vermelho, que domina a máscara de cor, morre aí — abaixo do chão o que
se vê é chão mais perto.

**Para cima não há portão.** Acima da barra fica o teto da arena, sem textura:
o estéreo devolve vazio em todo quadro com a câmera abaixo da barra. Exigir
espaço medido para cima seria exigir do sensor o que ele não mede; o
[ADR 0015](0015-envelope-vertical-com-veto-proprio.md) já decidiu que esse
eixo é protegido pela cota do perfil.

**O chão sai por geometria antes da cor procurar.** Carpete, postes e barra se
tocam e viram um componente vermelho só. O perfil por linha separa barra de
poste — centenas de pixels contra dezenas — mas não separa barra de carpete:
medido, com a câmera 0,6 m acima da barra o carpete é só 1,7× mais largo e a
engole no mesmo trecho. Chão não é ambíguo para a profundidade: é o plano
dominante da metade de baixo e o único com normal para cima.

**Alcance só é publicado se sobreviver a duas conferências.** Sustentação
mínima de retornos, e consistência entre espessura e alcance: uma barra de
diâmetro D a distância R ocupa `fy·D/R` pixels, então os dois juntos dizem
qual D foi implicado, e um D absurdo denuncia um alcance absurdo **sem
precisar saber D de antemão**. Medido: os quadros bons implicam 56 a 83 mm, e
o quadro a 0,60 m que publicava 3,58 m implicava 300 mm.

Sem alcance, a barra continua sendo publicada — **vista e não medida**. É
exatamente a informação que o comportamento precisa receber para entregar a
decisão vertical ao LiDAR e à cota do perfil, em vez de inventar uma cota.

**A seleção é a faixa mais alta**, e não a maior nem a mais próxima. Subir
acima da coisa vermelha mais alta do caminho livra também qualquer faixa
espúria abaixo dela; as outras duas escolhas não têm essa propriedade.

## Resultado medido

Contra as 22 caixas anotadas à mão, com IoU ≥ 0,3:

| regime | acerto |
|---|---|
| câmera na altura da barra ou abaixo (aproximando) | **13/14 — 93%** |
| câmera acima da barra (já passou a decisão) | 3/8 — 38% |
| total | 16/22 — 73% |

Falsos positivos: 2. E **todo alcance publicado está certo**:

| distância real | 0,80 | 0,80 | 1,00 | 1,00 | 1,30 | 1,30 |
|---|---|---|---|---|---|---|
| erro de alcance | −0,02 | −0,01 | −0,03 | −0,00 | −0,04 | −0,03 |
| erro da altura do topo | −0,01 | +0,01 | −0,01 | +0,02 | −0,01 | +0,00 |

Sete das dezesseis detecções dizem "sem alcance". É o estado honesto, não uma
falha: a conferência de espessura recusou três números que antes saíam errados
por mais de 1,7 m.

## Duas hipóteses minhas que a medida derrubou

Ficam registradas porque o custo de repeti-las é maior que o de lê-las.

**Cobertura de coluna por profundidade.** A ideia era separar a barra dos dois
postes exigindo que os pixels no alcance da barra cobrissem as colunas da
faixa. Medido, não separa nada: mediana 0,17 na faixa certa contra 0,15 nas
erradas, porque a própria barra devolve retorno esparso justamente onde
precisaria devolver. O que separa é cobertura **de cor** — 0,08 no par de
postes contra 1,00 na barra.

**Decompor o perfil de linhas por piso absoluto.** Barra e carpete ficam
ligados pelos postes e viravam um trecho só, `span=640 thickness=184`. O que
funciona é cada pico crescer até cair a uma fração **do próprio pico**.

## Limites

**Nada disto voou.** O número veio de 22 quadros de teleporte com caixa
anotada à mão, não de uma travessia.

Os 38% com a câmera acima da barra não foram perseguidos: nesse regime a
decisão de subir já foi tomada. Se a travessia precisar confirmar a barra de
cima, o número é esse e é ruim.

O dataset tem uma barra, numa arena, com uma iluminação. A separação entre
carpete e barra depende de o chão ser um plano ajustável; arena com desnível
ou câmera muito inclinada não foi medida.

E o campo `class` de 9 das 22 caixas veio anotado como `blue` para uma barra
com 93 a 100% de pixels vermelhos dentro. Foi corrigido por medida, com o
original em `labels.json.bak`, e o rotulador passou a avisar quando a classe
discorda do que está dentro da caixa — o erro que passa despercebido não é a
caixa torta, que se vê, é a classe trocada.
