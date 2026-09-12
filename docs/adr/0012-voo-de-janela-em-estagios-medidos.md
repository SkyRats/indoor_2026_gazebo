# ADR 0012 — Voo de janela em estágios medidos

**Status:** aceito para ensaios SITL · **Data:** 12/set/2026

## Decisão

Executar quatro ensaios independentes, cada um com perfil e relatório próprios:

1. Decolar e pairar: medir altitude real, erro lateral máximo e dispersão.
2. Alinhar a 1,5 m e segurar: medir erro lateral/vertical do centro e distância.
3. Aproximar até 0,6 m: medir deriva transversal durante a translação.
4. Atravessar: confirmar passagem do veículo inteiro pelo plano da janela.

Não avançar só porque um serviço retornou sucesso ou um temporizador terminou.
O avaliador usa `/link_states` para verificar os resultados; o comportamento
usa somente percepção RGBD, odometria canônica, estado AP e saúde da pilha.

O comportamento nasce desabilitado. Um serviço de habilitação só aceita o
pedido em GUIDED, armado, voando e com saúde/odometria recentes. O ensaio
habilita depois de concluir a decolagem; publicar antes disso cancela o
takeoff, mesmo que a proposta seja zero (ADR 0011).

Alinhamento e aproximação exigem permanência no alvo, não um único quadro.
A janela é escolhida por profundidade e associada à posição em `odom`;
uma janela distante da missão 2 não substitui automaticamente o alvo perdido.
O erro vertical é um veto à progressão, pois o envelope atual não permite
velocidade vertical. Não se compensa altura errada avançando. O veto vale
também durante a travessia enquanto a janela é visível; depois de cegar o
veículo já está comprometido, e parar dentro do vão é pior que seguir pela
odometria até completar o segmento.

O trecho final é medido pela odometria: `velocidade pedida × tempo` não prova
movimento, especialmente quando o shield veta a proposta. O shield continua
com autoridade de veto; o ensaio não reduz margens para fabricar uma passagem.

## Escolher pelo mais bem classificado, não pelo mais próximo

O detector publica **todos** os candidatos que sobrevivem aos seus quatro
testes. Quem escolhia um era o comportamento, e ele pegava o mais próximo.

Isso entrega o alvo a qualquer falso positivo que apareça na frente da janela
verdadeira — e como o alvo trava na primeira aquisição, para segurar a
associação entre quadros, o erro não se corrige sozinho.

A escolha passa a ser por **evidência conjunta**: fração do anel com a cor da
classe vezes fração do depth da borda que confirma o plano do PnP. As duas
estão em [0,1] e as duas significam "quanto do que foi medido apoia esta
hipótese", então o produto é apoio conjunto e não uma ponderação inventada.
Distância só desempata.

O status publica `confidence` e `candidates`, para que a escolha seja
auditável em vez de deduzida.

## Piscada de percepção não é motivo para parar

Primeiro voo medido: 94 perdas de detecção em 240 s, bloco visível mediano de
**0,35 s**, e só 3 dos 93 blocos chegaram aos 3 s de permanência exigidos.
O alinhamento não era lento — era **aritmeticamente impossível**, porque cada
perda zerava o cronômetro.

A janela é um marco estático em `odom`. Uma vez travada, uma piscada curta não
apaga onde ela está: o comportamento continua servindo o alvo pela odometria
enquanto o silêncio couber em `coast_timeout`, e só para quando passa disso.
Mas **etapa não fecha por extrapolação** — extrapolar mantém o veículo andando,
não prova que ele chegou.

O portão de avanço também estava errado de unidade. Era angular, 0,02 rad, que
a 1,5 m vale 30 mm — mais apertado que o ruído de rumo medido no próprio voo
(desvio 3,12°) e quatro vezes menor que a folga de 133 mm. Resultado: `vx = 0`
quase sempre, o que apareceu como avanço em passinhos. Agora é deslocamento em
metros, comparável direto com a folga.

Ganho sobre metros e não sobre ângulo tem uma segunda razão: o mesmo erro
lateral vira um ângulo maior conforme a janela se aproxima, então ganho
angular cresce como 1/distância justo no trecho sem margem.

## A tentativa única deixa a mesma evidência que a escada

`--attempt-all` dispensa **comprovar** as etapas anteriores com relatório, não
**executá-las**: a máquina de estados continua exigindo alinhamento e
aproximação antes da travessia, e todos os vetos seguem valendo.

Mas dispensar o relatório anterior tirava também a medida anterior. Uma
tentativa única percorria `align`, `approach` e `traverse` e o relatório
guardava só o último trecho observado — provava que atravessou e perdia
exatamente os números que justificavam atravessar. Agora o avaliador fatia a
verdade da simulação pelos intervalos de cada estágio e registra `per_stage`.

Cada etapa rende dois números, porque medem coisas diferentes: o máximo ao
longo do estágio e o valor assentado no fim dele. Em `align` o máximo inclui o
desalinhamento inicial, que é o que o estágio existe para remover — julgar por
ele reprovaria um alinhamento perfeito. Na travessia vale o máximo, porque o
veículo está dentro do vão o tempo todo.

Uma tentativa única só aprova se as três etapas tiverem medida registrada e
couberem na folga lateral. Etapa sem medida é reprovação, não omissão.

## Limites

Os parâmetros de ensaio não são evidência de precisão. Mesmo um ensaio aprovado
de pairado não certifica folga para atravessar. O relatório deve distinguir
etapa atingida, medidas e aprovação. Pouso exige confirmação do AP; não existe
desarme por temporizador. Cada tentativa usa uma pilha nova, pois a cadeia não
devolve autoridade após a primeira proposta.

O alcance sintético do SITL deve usar piso plano (`SIM_TERRAIN=0`), sem relevo
geográfico de Canberra. Ele não substitui a validação do rangefinder real.
