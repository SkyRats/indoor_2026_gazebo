# ADR 0018 — Aquisição, tracking próximo e clearance visual

**Status:** aceito · **Data:** 12/set/2026  
**Complementa:** [ADR 0008](0008-percepcao-rgbd-de-passagens.md),
[ADR 0009](0009-busca-por-profundidade-antes-da-cor.md),
[ADR 0010](0010-guinada-do-painel-pelo-lidar.md),
[ADR 0012](0012-voo-de-janela-em-estagios-medidos.md) e
[ADR 0016](0016-barra-medida-pelo-que-esta-em-volta.md)

## Problema

A busca depth-first respondia a uma pergunta útil — “há uma abertura atrás de
um painel?” — mas executava essa busca global em todo quadro e ranqueava
candidatos principalmente pelo suporte de cor. Uma estrutura azul ao fundo
podia, portanto, vencer a janela do painel frontal. Uma razão global de suporte
também escondia a ausência completa de um dos lados do painel, e o tamanho
obtido por PnP não era evidência independente: o próprio tamanho conhecido era
entrada do estimador.

Na aproximação ocorre ainda uma mudança física de observabilidade. O painel é
maior e sai do campo de visão antes da moldura interna. Exigi-lo até o commit
transformava esse evento esperado em perda de alvo. Continuar a busca global,
por outro lado, permitia trocar de janela no pior momento.

Para a barra, depth na faixa vermelha é intermitente porque o baseline estéreo
é horizontal e a estrutura também. A detecção antiga por perfil de linhas
horizontais desaparecia com roll e confundia “não segmentei neste quadro” com
“a barra saiu da imagem”. Nenhuma dessas ausências prova que o corredor está
livre.

## Decisão

### Janela: duas fases, um único marco

`WindowRGBDNode` continua sendo o único processo da percepção de passagem.
Antes do lock ele executa a busca depth-first global e exige, separadamente:

- fundo medido atrás do plano; depth ausente permanece desconhecido;
- suporte de superfície nos lados esquerdo, direito, superior e inferior;
- largura e altura obtidas pela interseção dos raios de `depth_quad` com o
  plano medido, independentes do PnP;
- painel frontal confirmado em distância e orientação pelo LiDAR;
- classe, centro em `odom`, dimensões, normal e painel consistentes por mais de
  uma observação e pelo tempo mínimo do perfil.

Entre candidatos válidos, vence a abertura azul pertencente ao painel frontal
mais próximo no corredor da missão; quantidade de azul não define o ranking.
Para refinar a borda, a máscara da cor é recortada pela abertura já encontrada
e pelo plano de profundidade que a envolve. Assim, uma superfície ao fundo com
o mesmo tom não se une à moldura em um único componente HSV; retorno ausente na
moldura fina continua desconhecido e não apaga a evidência de cor.
Ao confirmar, o nó salva pose, plano e cantos em `odom`, atribui um
`target_id` imutável e desliga a aquisição global.

Depois do lock, a pose salva é projetada em cada imagem com odometria, TF e
`CameraInfo`. A máscara HSV azul é processada somente na ROI prevista. Retas
dos lados fornecem correção de bearing: três lados, ou duas direções não
paralelas, produzem `FRAME_TRACKED`. Uma única direção atualiza apenas a
componente observável e aumenta a incerteza da outra; não cria pose completa.
Medição incompatível com a projeção fica fora das faixas locais e é rejeitada.

Os estados publicados em `/perception/window_track` são `SEARCH_PANEL`,
`ACQUIRING`, `GEOMETRY_LOCKED`, `FRAME_TRACKED`, `ODOM_COAST` e `LOST`.
`/perception/passages` permanece a saída compatível das observações geométricas
brutas. `measurement_stamp` só muda em `GEOMETRY_LOCKED` ou `FRAME_TRACKED`;
publicar a projeção de odometria não a transforma em medição visual.

`window_traverse` adquire apenas `GEOMETRY_LOCKED` e fixa o `target_id`. Em
`align` e `approach`, uma costa curta pode manter movimento ou produzir parada
suave, mas não fecha dwell nem libera estágio. Commit exige distância, erros
lateral e vertical, dwell e medida geométrica ou visual recente. Depois do
commit a perda de painel e moldura é esperada: o segmento congelado em `odom`
continua sob saúde, odometria e `safety_shield`, e termina somente com o corpo
inteiro além do plano. Não há integração do comando nem timeout aberto como
medida de progresso.

### Barra: visibilidade, medida e saída são fatos diferentes

A busca continua removendo chão medido e pixels de moldura. O eixo de uma
estrutura vermelha longa, fina e coberta é ajustado independentemente do roll;
persistência temporal confirma a track. Depth válido produz
`BAR_DEPTH_MEASURED`. Sem depth na faixa, cor, forma, contexto e persistência
podem produzir `BAR_VISUAL_ONLY`, mantendo `range_m` e `top_point` nulos.

O tracker usa `UNSEEN`, `CANDIDATE`, `TRACKED`, `EXITING_BOTTOM`,
`CLEARED_VISUAL` e `LOST_UNKNOWN`. `CLEARED_VISUAL` exige track confirmada,
subida comandada, movimento coerente para baixo, última observação junto à
borda inferior, extrapolação cruzando a borda e uma sequência curta sem
redetecção. Desaparecer no centro produz `LOST_UNKNOWN`; um quadro ausente não
produz clearance.

`bar_cross` libera `climb → over` somente por consenso recente 2-de-3:

1. saída visual coerente;
2. corredor LiDAR que passou de bloqueado para aberto;
3. odometria acima do último topo metricamente confirmado mais a folga.

Qualquer evidência recente falsa é contradição e veta a transição. Evidência
indisponível não é falsa, mas uma única evidência nunca basta. Se o topo nunca
foi medido, a terceira entrada fica indisponível. O detector de barra só é
armado quando o status da janela informa travessia comprometida e concluída;
perda de painel não é handover.

Isso deixava um buraco lógico sem solução nova: uma barra que nunca sai de
`BAR_VISUAL_ONLY` (baseline estéreo não mede a própria faixa) e cujo plano de
varredura do LiDAR não cruza a altura da abertura ficava só com a evidência
visual — nunca dois de três, portanto nunca libera por consenso, e `climb`
sobe até `max_altitude` e desiste com motivo observável (`TETO_SEM_LIBERAR`).
A extensão abaixo fecha parte desse buraco sem inventar um parâmetro novo.

### Subida medida por odom, não pelo estágio proposto

`climbing` — o sinal que confirma ao tracker visual que uma faixa descendo no
quadro é saída de fato, e não desaparecimento — vinha de reler, na percepção,
o estágio e a velocidade que o próprio `bar_cross` **propunha**. Era um laço
pela camada que deveria só consumir percepção: o comportamento podia estar em
`climb` propondo subida — por retentativa, veto do escudo, saturação — sem o
corpo ganhar um milímetro de altura, e o tracker via isso como confirmação.

Agora `climbing` vem de `ClimbRateEstimator` (`perception/bar_geometry.py`):
ganho de `z` em odom desde que a track atual começou, numa taxa acima de um
piso de ruído (0.03 m/s — bem abaixo do mínimo configurável de `climb_speed`,
bem acima do jitter de VIO/EKF). A odometria que a percepção já consome via TF
(o mesmo lookup `odom -> câmera` que localiza a barra) é a fonte; nenhum nó, 
tópico ou parâmetro novo. Dois casos ficam garantidos por construção: o
controlador pode dizer o que quiser, se o corpo não sobe o tracker nunca
declara `CLEARED_VISUAL`; se o corpo sobe de fato enquanto a barra sai pela
borda, ele declara.

### Topo por paralaxe vertical da própria subida

A barra visual-only tem `range_m`/`top_point` nulos porque a baseline
**horizontal** do estéreo não mede estrutura horizontal (ADR 0016). Mas a
subida do veículo é, ela mesma, uma segunda baseline — vertical — contra a
mesma estrutura, e essa combinação mede: cada quadro dá a posição da câmera em
`odom` e a direção do raio até o pixel do topo; com `H` = altura do topo e
`D` = distância horizontal ao longo da direção de visada média, a colinearidade
câmera-raio-topo é linear em `(H, D)` — `H − D·tanθᵢ = zᵢ − xᵢ·tanθᵢ` — e
`triangulate_bar_top_by_odom_parallax` (`perception/bar_geometry.py`) resolve
por mínimos quadrados pesados pelo ruído de pixel propagado (~1px/fy, escalado
pelo alcance implícito) e pelo resíduo do ajuste.

A função só devolve algo quando o baseline vertical é real (spread de tanθ
acima de um piso), a distância resultante é finita e positiva, dentro do
alcance de percepção existente, e as incertezas `σ_H`/`σ_D` ficam abaixo de
tetos internos (0.05 m e 0.5 m — não parâmetros públicos, porque não variam
por hardware ou cenário: são o ponto em que a estimativa deixa de valer a
pena publicar). Caso contrário, `None` — o mesmo silêncio que a depth ausente
já produzia.

Depth medido continua tendo prioridade; a paralaxe só preenche `top_point`
quando a depth não preencheu, e o estado permanece `BAR_VISUAL_ONLY` (nunca
finge `BAR_DEPTH_MEASURED`). `/perception/bars` ganha dois campos opcionais —
`range_source` (`'depth'` | `'climb_parallax'`) e `top_height_uncertainty_m`
— e o `bar_cross` soma `2·σ_H` à `vertical_clearance` quando a origem é
`climb_parallax`, em vez de tratar a incerteza como zero. Uma incerteza maior
que o teto que a própria triangulação aceita (não devia chegar ao
`bar_cross`, mas o campo vem de outro nó) conta como evidência indisponível,
nunca como contradição: um número ruim não deve vetar as outras duas.

**O buraco que sobra.** A paralaxe só existe depois que o veículo já subiu o
suficiente para gerar baseline vertical — não ajuda antes da subida começar,
numa subida abortada cedo, ou quando o baseline acumulado ainda não passa dos
tetos de incerteza. E ela não mede nada por si: sem alguma subida real (o
mesmo requisito do `ClimbRateEstimator` acima), continua só `BAR_VISUAL_ONLY`
com `climb` decidindo pelo teto, exatamente como antes desta extensão.

## Consequências e limites

Há seis parâmetros públicos novos, todos físicos ou temporais; timeout de
tracking da janela é derivado de `max_age`, e o consumidor continua usando o
`coast_timeout` existente. Não há novo nó, rede neural, ground truth ou
dependência além de OpenCV e NumPy.

O tracking local corrige bearing, não deriva livremente o marco em `odom`.
Ele não recupera um lock perdido e não estima depth monocular por tamanho.
O gap horizontal do LiDAR é apenas evidência adicional porque o plano do scan
pode não cruzar a altura da abertura. A barra visual-only não fornece altura.

Os testes sintéticos exercitam as transições e rejeições, mas não medem taxa de
falso positivo num dataset real, precisão em voo ou custo na Jetson Orin Nano
8 GB. Smoke test comprova composição e saúde, não precisão nem travessia. Uma
travessia só poderá ser declarada validada com relatório de voo reproduzível.
