# ADR 0030 — Cores medidas na arena montada, e o que elas desmentiram

**Status:** aceito para ensaio · **Data:** 21/set/2026

O operador fotografou a arena montada (`docs/REAL ARENA PHOTOS1.png` e
`2.png`, através da rede da gaiola). As tintas reais são bem mais escuras e
menos saturadas que as do `imav2026.material`, e os postes das janelas e das
barras são **amarelos**, não vermelhos. O simulador estava otimista em três
lugares, e só igualando as cores eles apareceram.

## Medida

Mediana por elemento na foto 2, com a rede filtrada pela luminância; HSV na
escala do OpenCV (H 0–179, S e V 0–255):

| elemento | RGB (0–1) | H | S p25 / p50 | material antigo (diffuse) |
|---|---|---|---|---|
| moldura azul | 0,19 0,22 0,45 | 116 | 144 / 154 | 0,06 0,12 0,85 (S≈237) |
| barra azul | 0,19 0,21 0,41 | 117 | 126 / 135 | 0,09 0,14 0,68 |
| moldura vermelha | 0,50 0,19 0,15 | 3 | 168 / 178 | 0,88 0,06 0,06 |
| barra vermelha | 0,55 0,22 0,22 | 0 | 138 / 151 | 0,62 0,09 0,09 |
| PVC vermelho | 0,49 0,19 0,15 | 4 | 163 / 177 | (o mesmo) |
| postes | 0,54–0,65 0,50–0,66 0,30–0,43 | 25–30 | 87–113 | vermelho |
| OSB | 0,63 0,60 0,47 | 24 | 65 | 0,72 0,57 0,35 (S=131) |

As matizes caem dentro das faixas do detector (vermelho ≤ 8, azul 90–135). A
saturação não: com `perception.saturation_min: 160` a máscara do próprio
detector (`opening_geometry.colour_masks`) cobre **29 % da moldura azul e 5 %
da barra azul** na foto; com 110, 96 % e 94 %. Fora da arena, a 110, sobram
roupas azuis de quem está em volta — a busca é por profundidade (ADR 0009), a
cor só rotula.

## Decisões

**Materiais iguais à foto.** `diffuse` = RGB da foto / 0,9 (a razão
foto/`diffuse` do OSB sob a luz do pavilhão), `ambient` na mesma proporção de
antes. Material novo `IMAV/PostYellow` para os postes de janela e de barra;
`IMAV/ObstacleRed` fica só com a barra vermelha e os tubos.

**`perception.saturation_min`: 160 → 110**, na base (vale para o drone real,
que é para quem a medida foi feita).

**Comentário em material só em linha própria.** O parser do Ogre descarta a
linha inteira quando há `//` depois de um valor e o material cai no branco
padrão, sem erro: o painel OSB e as duas molduras sumiram (run
`20260921T074521`, 1336 `aquisicao_sem_geometria`).
`test_material_values_carry_no_trailing_comment`.

**A memória do quadro de tubos não é trocada por um par mais longe.** Com as
cores novas a estéreo passou a ver o painel da janela 2 *através* do vão de
1,0 m do quadro — um segmento de ~1,0 m, a mesma assinatura dos dois postes
unidos pela travessa (ADR 0029). Run `20260921T075051`: memória certa na
entrega (0,50 m, centro 0,01) trocada no tick seguinte por esse par a 2,34 m;
o veículo atravessou os tubos 0,25 m fora do eixo, a 3 cm do poste de trás, e
passou por baixo do painel 2. Era "a última vista vence"; agora vale o que
concorda com a memória ou está **mais perto** que ela
(`agrees_with_memory`), e depois do plano frontal nenhum "quadro" adiante é
referência lateral (`lateral_reference(past_front=True)`). Memória falsa
continua sumindo sozinha: `recall` a descarta quando fica para trás.

**`bar_under.vertical_clearance` do circuito: 0,20 → 0,25** (o valor da base). A folga é contada
do `base_link`, não do topo do corpo. O 0,20 passava porque a tinta
supersaturada engordava a máscara da barra (41 px onde a geometria dava 27): o
alcance pela espessura saía curto e o fundo estimado ~0,11 m **baixo** — um
erro a favor. Com as cores reais a estimativa ficou quase certa (+0,025 m) e
sobraram 0,050 e 0,045 m sob a barra (runs `20260921T075932` e `080555`), com
0,24 m até o chão. Com 0,30 o ruído da mesma estimativa (0,33 a 0,47 m em odom
dentro de um só voo, run `20260921T081043`) levou o veículo ao piso. O vão
livre é 0,775 m para 0,25 m de corpo: ±0,14 m no melhor caso, contra ±0,07 m
de ruído — não há valor folgado. O que resolveria é não depender dessa
estimativa: as alturas de barra do rulebook são três (400/800/1200) e o
rangefinder mede o chão com centímetros; **não foi feito**.

## Evidência

Simulador com GUI, perfil `sim_m3_circuit` (Missão 1 + 3), verdade do Gazebo:

| run | estado | veredito | sob a azul | tubos: trás · travessa · diagonal |
|---|---|---|---|---|
| `20260921T074521` | materiais com `//` na linha do valor | FAIL (janela 1 nunca adquirida) | — | — |
| `20260921T075051` | materiais certos, sat 110 | FAIL (memória trocada; passou sob o painel 2) | — | — |
| `20260921T075932` | + memória protegida | PASS | 0,050 | 0,07 · 0,21 · 0,13 |
| `20260921T080555` | + sem quadro depois do plano frontal | PASS | 0,045 | 0,09 · 0,21 · 0,13 |
| `20260921T081043` | + `vertical_clearance` 0,30 | FAIL (tocou o piso sob as azuis) | — | — |
| `20260921T081644` | `vertical_clearance` 0,25 | PASS | 0,083 (0,20 do chão) | 0,04 · 0,21 · 0,13 |

A margem "trás" dos tubos (0,04–0,09) é o recuo de busca do `window_traverse`
diante da janela 2, que fica a 1,0 m do poste de trás (ADR 0029): anterior a
este ADR (0,047 no run `20260920T123622`) e não tocado aqui.

## O que não foi medido

As fotos são de **uma** câmera, através da rede, sob a luz de uma manhã; a
ZED tem outra exposição e outro balanço de branco. Antes de voar, conferir com
a imagem da própria ZED que as máscaras azul e vermelha fecham as molduras e as
barras (`/perception/debug/image`). No drone real `vertical_clearance` ficou em
0,20: o corpo lá tem só 0,05 m acima do `base_link` (0,15 m sob a barra com a
estimativa certa), e o viés da espessura com a ZED real não foi medido.
