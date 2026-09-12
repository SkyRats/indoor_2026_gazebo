# ADR 0009 — Busca por profundidade antes da cor

**Status:** aceito para protótipo de observação · **Data:** 12/set/2026
**Supera:** a ordem de detecção do [ADR 0008](0008-percepcao-rgbd-de-passagens.md)

## O que muda

O ADR 0008 mandava a cor **procurar** a passagem e a profundidade **verificar**.
Esta decisão inverte: a profundidade procura, a cor rotula.

Uma passagem é um buraco — região atrás de uma superfície próxima que é ela
mesma plana — e isso é uma afirmação geométrica, não fotométrica. A cor então
responde a única pergunta que sobra, vermelha ou azul, que é de onde vem a
pontuação (1 pt contra 0,5 pt na Missão 1).

Os contratos do ADR 0008 continuam: `/perception/passages`, os estados
`POSE_ONLY` e `DEPTH_VERIFIED`, o timestamp do sensor, a TF no instante da
captura, o rastreamento em `odom`, e nada de comando de voo.

## Por que a ordem importa

Medido no `imav2026.material` da própria arena:

| superfície | H | S |
|---|---|---|
| janela vermelha | 0 | 238 |
| **tapete vermelho** | 0 | 234 |
| **barra vermelha e postes** | 0 | 218 |
| janela azul | 117 | 237 |
| barra azul | 117 | 221 |
| OSB (painel de madeira) | 18 | 131 |

**O tapete, a barra e a janela vermelha têm exatamente o mesmo matiz.** Nenhum
limiar de cor os separa — só a geometria. Procurar por cor é procurar por uma
propriedade que três objetos diferentes compartilham.

Na primeira execução da versão por cor, o detector propôs duas aberturas na
estrutura de madeira: OSB em S=131 passando pelo limiar de vermelho. A
saturação mínima subiu de 80 para 160 por causa disso, com a tinta em 218–238
e a madeira em 124–131 — folga dos dois lados, e agora é uma cota medida.

No hardware o argumento é mais forte: matiz sob iluminação de arena é a
entrada menos confiável disponível. Usada para procurar, um limiar ruim não
acha nada. Usada para rotular, um limiar ruim rebaixa uma passagem que já foi
localizada geometricamente.

## Quatro testes, quatro falsos positivos diferentes

1. **Suporte próximo e plano em volta** (`surround_near_ratio`,
   `surround_plane_tolerance`) — rejeita barra e poste, que não têm superfície
   em volta. O anel de suporte precisa ser mais largo que a barra.
2. **Degrau atrás** (`background_step_m`) — rejeita quadrado pintado em
   superfície plana. É diferencial, então o viés de profundidade se cancela.
   Degrau negativo, com a borda mais longe que o meio, é saliência e não vão;
   o mesmo teste cobre os dois casos.
3. **Evidência de fundo** (`opening_evidence_ratio`) — o vão precisa ter
   leitura válida de profundidade, e não apenas ausência de leitura.
   A primeira versão tratava buraco sem retorno como degrau infinito e
   aceitava, o que transformava qualquer trecho sem textura cercado por
   superfície próxima e plana em janela no fundo da cena, com frequência
   alta em voo. O ADR 0008 já exigia que depth ausente permanecesse
   desconhecido; o código dizia o contrário.
4. **Cor no anel fino** (`border_colour_ratio`) — rejeita buraco sem pintura,
   que é porta ou vão entre obstáculos e não pontua.

## A busca parte da superfície, não da região distante

Procurar regiões distantes em termos absolutos funciona de longe e falha de
perto — que é justamente quando importa. Aproximando-se da janela, o que se vê
pelo vão (a barra vermelha da Missão 1, o piso, a estrutura do hall) entra
dentro do portão de alcance e passa a contar como superfície. O buraco deixa
de existir como região distante e o candidato nunca se forma.

Medido: painel a 1,0 m com fundo a 8,0 m devolvia um candidato; o mesmo painel
com a barra a 3,2 m pelo vão devolvia **zero**. Em voo isso aparecia como
"quando a janela está bem grande na tela ele não a encontra e prefere um falso
positivo lá no fundo".

Agora a iteração é sobre **superfícies próximas** (`min_surface_area_px`), com
o plano ajustado em cada uma, e o que conta como *atrás* é sempre relativo a
esse plano. O portão de alcance só serve para achar superfície.

## A superfície tem de encarar a câmera, e o vão é um buraco nela

Duas regras que só apareceram quando o dataset rotulado permitiu medir, e que
juntas levaram a detecção de **40% para 70%** sem nenhum falso positivo.

**Encarar a câmera** (`surface_facing_min`). De longe a máscara de proximidade
funde painel, tapete e paredes num componente só, e o tapete tem área muito
maior — então o RANSAC escolhia o **chão**, e tudo acima dele virava falso vão.
Medido: `|nz|` do painel a 1,2 m é **1,00** e o do chão a 2,0 m é **0,01**.
A separação é total. Atravessa-se buraco em parede, não no chão.

**Buraco *na* superfície** e não qualquer coisa atrás do plano dela. De longe
o painel vira uma ilha pequena na imagem, "atrás" passa a incluir o corredor
inteiro em volta, a abertura funde com o mundo e o conjunto encosta na borda —
24 rejeições por `touches_image_border` a 3,5 e 4,0 m. A busca agora fica
confinada à silhueta da própria superfície.

### Faixa útil medida

| distância | acerto |
|---|---|
| 0,5 m | 1 de 3 — a janela sai do quadro com deslocamento lateral |
| **0,7 a 2,5 m** | **18 de 18** |
| 3,0 m | 2 de 3 |
| 3,5 a 4,0 m | 0 de 6 |

Erro de centro mediano de **1,5 px**. A faixa cobre a missão: aquisição a 3 m,
standoff a 0,6 m, travessia. Além de 3 m o detector não serve, e o perfil não
deve fingir que serve.

Uma hipótese descartada por medição: fechamento morfológico na região atrás,
para juntar fragmentos, **piorou** (37% → 17%). `behind_close_px` ficou em 1,
desligado, com a evidência registrada no schema.

## O que "atrás" significa

Contra o **plano local**, não contra um alcance absoluto. O portão de alcance
(`gate_depth`) só semeia a busca.

Isto não é refinamento: com limiar absoluto a Missão 1 quebra. A barra
vermelha fica logo atrás da janela azul e, dentro do portão, conta como
superfície — ela parte a abertura em lascas, e nenhuma delas é uma janela.
Medido contra o plano do painel, a barra está 1,6 m atrás dele e o buraco
continua um buraco. O ajuste de plano é RANSAC: a contaminação do anel pela
barra é uma superfície coerente, não ruído espalhado, e mínimos quadrados
reponderados convergem para uma inclinação entre as duas.

## Duas dimensões por classe

`<classe>_frame_inner_*` é a borda pintada; `<classe>_aperture_*` é o vão do
painel. A borda de cor mede a primeira, a borda de profundidade mede a
segunda, e o nó escolhe a cota conforme a origem da borda — trocá-las escala a
pose ao longo do raio, que é o erro de 19 cm documentado no ADR 0008. Só
`aperture_*` entra na checagem de folga contra o envelope.

## Custo e limites medidos

O detector passou de 3,7 ms para 68 ms por quadro em 640×480. Em 1280×720 da
ZED isso não fecha sem processar por região de interesse: **o caminho do
hardware ainda não é viável nesta forma.**

A orientação é mal condicionada de frente: 16° de erro de normal com um único
candidato IPPE, contra 1,34° em vista oblíqua — observabilidade, não escolha
de ramo. Resolvido separando o que cada estimador mede bem: a distância vem do
tamanho aparente pelo PnP, a orientação vem do plano RANSAC do painel em
volta. Medido na janela azul a 1,6 m: 13,6 mm e 4,65°, contra 13,5 mm e 16°
antes. A janela vermelha ainda não passa o portão de forma e continua no IPPE,
com 20,6°.

Múltiplas vistas seguem sendo o caminho estrutural, para as duas classes e
para o viés de escala. Números em
[mission1_perception.md](../mission1_perception.md).
