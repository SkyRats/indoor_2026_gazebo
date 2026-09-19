# Auditoria do Rulebook

## O que foi auditado, e o que não pôde ser

**O `Rulebook_IMAV2026_V4-1.pdf` não existe nesta máquina.** Procurado em toda
a árvore de arquivos e em `~/Downloads`; o único exemplar presente é
`Rulebook_IMAV2026_V3.pdf` (não rastreado pelo Git, 2,8 MB), que também está em
`~/Downloads`. O `graphify-out/GRAPH_REPORT.md` igualmente não existe.

Portanto **esta é uma auditoria contra o V3**, e ela serve a dois propósitos:

1. registrar o que o simulador assume hoje e de onde cada cota veio, para que a
   comparação com o V4 seja uma leitura de tabela, não uma arqueologia;
2. listar o que já é divergente ou incerto **dentro do próprio V3**.

Nada da arena foi alterado nesta sessão. A regra é: **diferença rastreável ou
diferença nenhuma.**

## Premissas do V3 codificadas no simulador

| item | V3 | onde está no repositório | confere |
|---|---|---|---|
| arena | 14 × 7 × 4 m | `worlds/imav2026_indoor.world`, `models/imav2026_arena` | sim |
| pé-direito do hall | 7,90 m | hall modelado com teto | sim |
| piso | tapete vermelho + três faixas de papel floral | `imav2026_arena`, faixas de 0,6 m em y = −1,8 / 0 / +1,8 | sim |
| janela azul | 600 × 500 mm a 1,20 m | `win_panel_*` / `frame_blue_*` em x = 1,5 | sim |
| janela vermelha | 400 × 400 mm | `frame_red_*` em x = 1,5 | sim |
| barra vermelha (voar por cima) | altura ajustável | obstáculo B em x = 2,5 | sim |
| barras azuis (voar por baixo) | altura ajustável | obstáculo C em x = 3,5 e 4,5 (quadros próprios, 1 m entre eles) | sim |
| tubos PVC | diâmetro 10 cm | obstáculo D | sim |
| plataforma de pouso | 80 × 80 cm, ArUco 5×5 do mesmo tamanho | `models/landing_platform` | sim |
| modos da plataforma | parada · translação 0,1 m/s · pitch com translação | `<mode>` do plugin | parcial, ver abaixo |
| massa máxima indoor | 3 kg | — | não modelado |
| kill switch | obrigatório | — | não aplicável em SITL |
| drones simultâneos | até 3 | — | não modelado |
| fator de autonomia A | 0,4 / 0,7 / 1 | — | não modelado |

## Divergências e incertezas já dentro do V3

### 1. Pitch da plataforma: 10° no texto, ±15° na figura

O texto da p.14 diz "10° pitch, with translation at 0.1 m/s"; a Fig.7 anota
"Pitch ±15". O modelo segue a **figura** (±15°), e o comentário em
`models/landing_platform/model.sdf` registra a escolha e como trocar
(`<pitch_amplitude>` para 0,1745 rad).

Isto **precisa ser confirmado com a organização**. Quinze graus é o caso mais
difícil, então a escolha atual é conservadora — mas é uma escolha, não um dado.

### 2. A janela vermelha não é passável pelo drone atual

Esta é a conclusão com maior consequência da auditoria.

    folga = abertura − envelope − 2 · margem

| janela | abertura | folga com envelope 0,333 m e margem 0,05 m | pontos |
|---|---|---|---|
| azul | 600 mm | **+0,167 m** — viável | 0,5 pt |
| vermelha | 400 mm | **−0,033 m** — inviável | 1 pt |

Mesmo com margem zero, a janela vermelha deixaria 33,5 mm por lado. **O ponto
que vale o dobro é o que o drone não passa.** Há três saídas, e nenhuma é
gratuita:

- reduzir o envelope abaixo de ~0,30 m (mexe em propulsão e inércia — o modelo
  atual já é o Iris escalado por 0,4688 justamente para caber nos 600 mm);
- aceitar margem menor que 3 cm, o que exige erro lateral de controle medido,
  e ele **não foi medido**;
- abrir mão de 1 ponto por janela na Missão 1.

Os cenários de bancada `gate_600.world` e `gate_400.world` existem por causa
disso: o primeiro para atravessar, o segundo para verificar que o sistema
**recusa** — o centro do drone cabe e o drone não.

### 3. Cotas que vêm de figura, não de texto

As alturas das barras vermelha e azuis são "ajustáveis" no V3, sem valor no
texto. O que está no simulador veio das Figs. 12–13 e é aproximação de leitura
de figura. A altura escolhida muda a pontuação (0,25 / 0,5 / 0,75 pt), então
vale confirmar antes de otimizar por ela.

### 4. A moldura pintada invade o vão em 15 mm por lado

O vão azul da arena mede 600 × 500 mm — é o painel OSB que define a passagem,
e nisso o asset confere com o V3. Mas as barras coloridas de 30 mm estão
**centradas na borda do vão**, então a borda interna visível mede 570 × 470 mm:
o que uma câmera mede não é o que o drone atravessa.

Isso importa duas vezes. Para a percepção, já custou 19 cm de erro de pose até
a distinção virar dois parâmetros separados
([docs/mission1_perception.md](mission1_perception.md)). Para a folga, a conta
da seção 2 continua valendo, porque o envelope passa pelo vão do painel e não
pela tinta.

**O V3 não diz se a moldura real fica dentro, em cima ou fora da borda.** A
escolha do asset é uma leitura de figura. Quando houver a arena real, medir a
borda interna colorida é medição de campo obrigatória: é dela que sai
`perception.frame_inner_*`, e errá-la escala toda pose estimada.

### 5. Missões 2, 3 e 4 não estão modeladas

Sala escura (M2), lançamento em ponto quente (M3) e inspeção de turbina (M4)
não têm cenário. A arena reproduz a Missão 1 e o pouso de precisão.

## O que verificar quando o V4-1 chegar

Ordem de impacto no que já está construído:

1. **Dimensões da arena** (14 × 7 × 4). Mudou → `imav2026_arena` e o hall.
2. **Tamanhos das janelas.** É a cota que decide se o drone cabe; qualquer
   mudança refaz a conta de folga acima — e move `perception.aperture_*` e
   `perception.frame_inner_*` junto, que são cotas diferentes (seção 4).
3. **Pitch da plataforma** — resolver os 10° contra os ±15°.
4. **Massa máxima indoor** (3 kg no V3) e restrições de hardware.
5. **Fórmula de pontuação e fator de autonomia** — o V3 dá
   `S1 = 4·(Win·A11 + BarR·A12 + BarB·A13 + Tub·A14)·W1 + B1 + La1 + SF1`.
6. **Regras de segurança**: kill switch, número de drones simultâneos, zonas.
7. **Missões novas ou removidas.**

Sugestão de procedimento: colocar o V4-1 na raiz, reler este documento linha a
linha e registrar cada diferença **antes** de tocar em qualquer `.sdf`. Os
arquivos afetados por mudança de geometria são
`src/imav_sim/models/imav2026_arena/model.sdf`,
`src/imav_sim/models/landing_platform/model.sdf` e
`src/imav_sim/worlds/imav2026_indoor.world`.

Os mundos de bancada (`precision`, `thin_posts`, `gate_*`, `misaligned`,
`braking`) são gerados por `src/imav_sim/tools/make_precision_worlds.py` e não
pretendem reproduzir a arena — são casos de teste de capacidade. Se as
dimensões das janelas mudarem no V4, mudam as constantes daquele gerador.

## Adendo — o V4 chegou (13/set/2026)

`docs/Rulebook_IMAV2026_V4.pdf` está no repositório. Lido para a Missão 1
(4.4.1, Figs. 6, 7, 12 e 13):

| item | V4 | arena |
|---|---|---|
| arena | 14 × 7 × 4 m, três faixas florais de 0,6 m | igual |
| painel de janelas | 1500 de largura, postes de 1200; azul 600 × 500, vermelha 400 × 400 | igual (`win_*`, `frame_*`) |
| barra vermelha | degraus 1200 / 1600 / 1980 | 1600 (degrau 2) |
| barras azuis | degraus 400 / 800 / 1200 | 800 (degrau 2) |
| obstáculo de tubos | PVC 100 mm; dois postes frontais a 1000, travessa a 461, diagonal a 45° de 922 até o alto, **terceiro poste central 1000 atrás**, 2000 de altura, sem travessa no topo | refeito assim (`tube_front_l/r`, `tube_h_low`, `tube_diag`, `tube_back`) |
| passagem pelos tubos | "through a pipe passage" — atravessa-se | `tube_pass`: por cima da travessa a 0,76 m, à esquerda, ao lado do poste de trás |
| segunda janela | "two areas with two types of windows" | painel copiado em x = 8,2 |
| pontuação | Tab. 2: janela 1 / 0,5 pt; barras 0,25–0,75 pt por degrau; tubos 0,5 pt; bônus por missões; peso; pouso 1 / 2 pt; A1 = 0,4 / 0,7 / 1 | não modelada |

Fica em aberto o layout longitudinal exato da Fig. 7 (ordem e espaçamento
dos obstáculos no eixo): as cotas da figura (1000 / 1500 / 1700) não foram
conciliadas com as posições da arena, que seguem a ordem da sequência da
missão. A leitura das figuras em alta resolução está em
`docs/adr/0019-circuito-da-missao-1-por-bastoes.md`, revisão 4.
