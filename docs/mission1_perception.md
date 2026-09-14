# Missão 1 — protótipo de percepção RGB-D

## Plano e entregáveis

1. Padronizar entradas: RGB retificado, depth alinhado em metros, CameraInfo
   da mesma geometria e confiança quando disponível.
2. Calcular depth estéreo na simulação com OpenCV StereoSGBM; invalidar
   disparidades inconsistentes. Consumir depth do ZED SDK no hardware.
3. Segmentar moldura azul com HSV, localizar quadrilátero interno, estimar
   posição/orientação por IPPE e verificar o plano com depth da moldura.
4. Transformar no instante da captura para `odom`, associar observações e
   publicar janela, normal, entrada, saída e diagnóstico no RViz.
5. Medir erro contra geometria conhecida e impacto na odometria de 30 Hz.

Este entregável não executa decolagem, travessia ou pouso. As próximas fases
são: validar controle em movimento; atravessar a janela azul; acrescentar
barras/tubos; coordenar a missão; pousar e selecionar rota por pontuação.

## Contrato

Entradas do detector (remapeadas pelo launch): `rgb`, `depth`, `camera_info`
e `confidence`. Imagem e depth têm timestamp compatível; confiança só é usada
para o quadro correspondente. Depth inválido não é espaço livre.

Saídas propostas: `/perception/passages` (JSON versionado),
`/perception/window_track` (JSON versionado), `/perception/bars` (JSON
versionado),
`/perception/markers` (MarkerArray), `/perception/debug/image` (Image) e
`/perception/status` (JSON). Estado saudável significa processamento recente;
nenhuma janela visível é um resultado válido. `POSE_ONLY` distingue estimativa
PnP de uma observação `DEPTH_VERIFIED`. Nenhuma das duas autoriza voo sozinha.

`/perception/passages` continua contendo somente observações geométricas brutas.
`/perception/window_track` expõe aquisição, lock, tracking local da moldura,
costa por odometria e perda sem renovar `measurement_stamp` durante predição.
Após o lock a busca global é desligada e a máscara azul roda na ROI projetada.
Em `/perception/bars`, os campos opcionais distinguem `BAR_VISUAL_ONLY` de
`BAR_DEPTH_MEASURED`; consumidores antigos continuam lendo a lista `bars`.
A política e suas limitações estão no
[ADR 0018](adr/0018-aquisicao-tracking-e-clearance-visual.md).

O frame da passagem tem X para a direita da janela, Y para baixo e Z na
direção de travessia. Entrada é centro menos Z × distância de aproximação;
saída é centro mais Z × distância. A margem do veículo é reutilizada do
perfil, mas a checagem do volume percorrido ainda não foi implementada.

**Duas dimensões diferentes, e confundi-las custa caro.** O que o detector
mede é a *borda interna da moldura pintada*
(`perception.frame_inner_*`); o que o drone atravessa é o *vão do painel*
atrás dela (`perception.aperture_*`). Na arena simulada a tinta invade o vão
em 15 mm por lado: 0,57 × 0,47 m de borda para 0,60 × 0,50 m de passagem.
O PnP escala a pose linearmente com a dimensão assumida, então usar o vão no
lugar da borda empurrou a janela 19 cm para longe — erro ao longo do raio da
câmera, invisível na reprojeção e suficiente para a profundidade da moldura
nunca confirmar o plano. `test_window_perception` amarra os dois valores à
geometria do `imav2026_arena`, e `aperture_*` é o único que entra na checagem
de folga contra o envelope.

## Tecnologia e limites

OpenCV/cv2 + NumPy no protótipo, `cv_bridge`, `message_filters` e `tf2_ros`.
Bibliotecas numéricas executam o trabalho pesado em código nativo. Frequência
de percepção é limitada pelo perfil; filas curtas descartam trabalho velho.
A presença de GPU não acelera automaticamente o StereoSGBM do OpenCV.

Uma janela vazada exige medir a moldura, nunca o centro do vão — mas **o
motivo medido não é o que se supunha**. A expectativa era ler a parede ao
fundo. No simulador, o centro do vão devolve 2,50 m com 100% dos pixels
válidos, exatamente o plano do painel em volta: sem textura dentro da
abertura, o StereoSGBM propaga a disparidade da vizinhança e preenche o buraco.
O fundo real (teto do hall, 6–7 m) nunca aparece. Fundo vazado ou disparidade
preenchida, a conclusão é a mesma: o centro não localiza a janela. A pose IPPE
também pode ser ambígua; erro de reprojeção e suporte de depth são registrados.

Fontes: [OpenCV HSV](https://docs.opencv.org/4.x/da/d97/tutorial_threshold_inRange.html),
[PnP/IPPE](https://docs.opencv.org/4.9.0/d5/d1f/calib3d_solvePnP.html),
[StereoSGBM](https://docs.opencv.org/4.x/d2/d85/classcv_1_1StereoSGBM.html),
[ZED ROS 2](https://docs.stereolabs.com/docs/integrations/ros-2/zed-stereo-node),
[confiança ZED](https://www.stereolabs.com/docs/depth-sensing/confidence-filtering).

## Evidência

Run `20260912T010855.490500Z-sim-sim_m1_perception`, drone parado no chão,
janela azul a 2,84 m da câmera. Avaliador: `tools/measure_window.py`, que lê a
verdade do próprio `imav2026_arena` e nunca alimenta o detector.

| medida | valor | critério |
|---|---|---|
| detecções em 30 s | 216 a 7,20 Hz | teto do perfil é 8 Hz |
| RMSE de translação | **0,035 m** | < 0,050 m |
| erro médio da normal | **1,34°** | < 5° |
| fração `DEPTH_VERIFIED` | **1,00** | ≥ 0,60 |
| deriva da câmera no ensaio | 1,4 × 10⁻⁵ m / 0,006° | estacionária |

Antes de separar borda e vão (run `20260912T002524`, mesmo código, dimensão
errada): 0,187 m de RMSE, 2,24° e **nenhuma** observação confirmada por
profundidade. O critério antigo do avaliador, 0,2 m, era maior que a folga
inteira do vão e aprovou esse erro; hoje o teto é 0,05 m, metade da folga por
lado (0,1335 m com o envelope de 0,333 m).

**Resíduo conhecido.** Os 3,5 cm restantes são 94% ao longo do raio da câmera,
1,2% da distância — assinatura de escala, não de ruído. A borda interna ocupa
cerca de 61 px a 2,9 m, e o contorno do `findContours` corre pelo centro dos
pixels do buraco: sub-pixel de viés basta para explicar o valor. O erro cresce
linearmente com a distância, então **a medida a 2,9 m não autoriza conclusão a
8 m**. Próximo passo natural é refino sub-pixel dos cantos antes do PnP.

**Custo na odometria.** Mesmo run, `./tools/imav benchmark cuvslam
--duration 60`, comparado ao `20260911T235348-sim-sim_cuvslam` sem percepção:

| | sem percepção | com percepção |
|---|---|---|
| `/localization/odom` | 30,75 Hz | 30,27 Hz |
| `left` / `right` | 30,74 / 30,73 Hz | 30,24 / 30,19 Hz |
| tempo de tracking (média) | 18,0 ms | 19,1 ms |
| veredito de cadência | PASS | PASS |

O piso é 28,5 Hz: a percepção custou 1,6% da taxa e 1,1 ms por quadro de
tracking. O StereoSGBM bidirecional é o item caro, cerca de 100 ms por quadro
em CPU; o detector em si gasta 3,7 ms.

**Granularidade real da verificação por profundidade.** A moldura pintada tem
30 mm e o painel fica 20 mm atrás dela. Medido no run: a faixa sobre a borda
devolve 2,50–2,52 m, o painel em volta devolve 2,50 m, e a geometria diz que a
moldura está a 2,41 m e o painel a 2,43 m. Com `fx·baseline` = 20,2 e
disparidade de ~8 px nessa distância, **1 px de disparidade vale 0,3 m de
profundidade** — o sensor simulado não separa a moldura do painel, e há um viés
positivo de ~7 cm. Ou seja: `DEPTH_VERIFIED` hoje afirma "existe uma superfície
plana onde o PnP disse, dentro de 0,15 m", não "a moldura pintada está ali".
É verificação honesta contra falso positivo grosseiro — uma janela desenhada
num pôster plano seria aceita se estivesse na distância certa — e não é
medição fina. Na ZED a 1280×720 a disparidade dobra, o que melhora o número
sem mudar a natureza do limite.

## Busca por profundidade (ADR 0009)

A ordem mudou: a profundidade procura, a cor rotula. Run
`20260912T02*-sim-sim_m1_perception`, drone **na altura da janela**
(`hold_pose`, 0,87 / −0,35 / 1,70), porque no chão a linha de visão pelo vão
sobe 31° e sai por cima da arena — atrás da janela azul não há nada, e sem
fundo não existe degrau para medir.

| | azul | vermelha |
|---|---|---|
| distância | 1,609 m | 1,779 m |
| erro de translação | **13,5 mm** | 56,3 mm |
| erro de normal | **1,76°** | **1,66°** |
| origem da orientação | `scan_panel` | `scan_panel` |
| `DEPTH_VERIFIED` | 100% | 100% |
| `geometric_fit` | `true` | **`false`** |

Veredito do avaliador: **`PASS`**, sem critério reprovado, reprodutível em
medições repetidas (normal média 1,76° e 1,71°).

As duas janelas são achadas e classificadas certo, e a vermelha sai marcada
como não passável sem ninguém ter escrito isso no código: é a conta de folga
do [rulebook](rulebook_v4_audit.md) contra `red_aperture_width` = 0,40 m e o
envelope de 0,333 m com 0,05 m de margem.

### A orientação de frente, e como ela foi resolvida

O IPPE sozinho errava a normal em **16°** na azul e 20,6° na vermelha, com
erro constante quadro a quadro e **um único candidato sobrevivente**: não é a
ambiguidade planar escolhendo o ramo errado, é mau condicionamento. Num
quadrilátero quase frontal a inclinação é mal observável — os pontos de fuga
vão para o infinito e 1 a 2 px de erro de canto viram 16°. A mesma pilha
entrega 1,34° a 2,9 m em vista oblíqua, e a aproximação para travessia é
justamente de frente.

A informação melhor já estava sendo calculada e jogada fora. O `openings()`
ajusta um plano RANSAC ao **painel em volta** — milhares de pixels, área
larga — e a janela é coplanar com ele. Medido a 1,6 m, erro da normal desse
plano contra o eixo real, por raio do anel:

| raio do anel | 15 px | **25 px** | 40 px | 60 px | componente próximo inteiro |
|---|---|---|---|---|---|
| erro de normal | 4,05° | **2,84°** | 4,64° | 4,76° | 88° |

Acima de 25 px o anel come a estrutura vizinha; o componente próximo inteiro é
inútil porque engloba chão e paredes. `surround_ring_px` foi para 25 por causa
desta tabela.

Trocar a pose inteira pela ancorada no plano não serve: a normal cai para
4,65°, mas a translação piora de 13,5 para 37,2 mm, porque a posição passa a
depender da distância do plano. **Cada estimador entrega o que observa bem.**
O tamanho aparente fixa a distância, e isso o PnP mede bem mesmo de frente; a
inclinação vem do painel. A pose publicada combina os dois, e a origem sai em
`pose_source`.

Um detalhe que quase escondeu o resultado: o portão de reprojeção rejeitava a
pose ancorada, a 3,7 px contra teto de 3. **Reprojeção é cega à inclinação de
frente** — é exatamente o que o IPPE minimiza enquanto erra a normal —, então
usá-la como critério descartava a estimativa melhor por ser pior na métrica
errada. O portão da pose ancorada é `max_aspect_error`: o quadrilátero, posto
naquele plano, tem a forma conhecida?

### O LiDAR resolve, e por uma razão que não é de ajuste (ADR 0010)

> **13/set/2026:** o LiDAR queimou. A reta abaixo continua sendo ajustada,
> agora sobre a faixa horizontal da profundidade estéreo publicada em `/scan`
> pelo `depth_scan` ([ADR 0020](adr/0020-varredura-pela-profundidade-estereo.md)).
> Os números desta seção são os do LiDAR e não foram remedidos.

Nenhum estimador monocular ia consertar isto, porque a informação não está na
imagem: de frente a câmera não tem baseline angular para a guinada. O LiDAR
2D que já está no drone mede alcance ao longo de uma reta longa atravessando
a mesma parede, e é exatamente essa a medição bem condicionada dessa rotação.

| estimador da guinada | erro medido |
|---|---|
| IPPE sobre 4 cantos | 16° |
| plano RANSAC por profundidade | 2,8–7,4° |
| **reta RANSAC do LiDAR** | **0,14°** |

Não é sorte de simulador: `0,010 m / 0,8 m / √69 = 0,09°`, e o resíduo medido
de 10,6 mm bate com o ruído de 0,01 m do perfil.

O perfil frontal do scan com o drone na altura da janela mostra o painel a
1,70 m, os raios atravessando o vão, e — a 3,196 m — **a barra vermelha vista
através da janela**, confirmando por um sensor independente o cenário da
Missão 1. Onde os ecos param de voltar do painel está a abertura, medida
diretamente, sem PnP e sem dimensão conhecida.

**Nenhuma referência de gravidade entra nisso**, e essa foi uma correção
necessária. A primeira versão combinava a reta do LiDAR com a vertical, e a
vertical só podia vir do `odom`: uma medição deu 0,91° e a repetição deu
5,87°, porque o cuVSLAM havia degradado entre as duas. Como o plano contém a
reta, basta remover da normal da visão a componente ao longo dela — o que a
câmera observa mal naquela direção simplesmente não sobrevive.

Duas salvaguardas foram necessárias, ambas descobertas medindo. O scan precisa
ser fresco, senão carrega a guinada de uma parede da qual o veículo já virou.
E precisa concordar com o plano da visão dentro de `scan_max_disagreement_deg`:
sem isso o RANSAC prefere a **parede do corredor**, com 15 m de extensão
contra 1,5 m do painel, porque ela é mais longa e corre na direção do olhar.

**O que ainda não está resolvido.** A translação da janela vermelha continua
em 56,3 mm contra 13,5 mm da azul — o LiDAR não mexe nisso, porque a distância
vem do PnP. O `span_m` de 15 m que a vermelha reporta é suspeito: o ângulo sai
certo e o teste de coerência aprova, mas o conjunto de inliers inclui ecos
distantes que provavelmente não são o painel; `off_plane_deg` é publicado para
que isso seja observável. E múltiplas vistas seguem sendo o caminho para o
viés de escala e para a extensão vertical.

O custo subiu de 3,7 ms para 68 ms por quadro em 640×480 — cabe nos 125 ms de
8 Hz, mas em 1280×720 da ZED não fecha sem recorte por região de interesse.
Rejeitar cedo a semente que encosta na borda da imagem já cortou de 105 ms
para 68 ms; o resto é rotulagem de componentes em imagem inteira, uma vez por
semente.

**O que esta medição não cobre.** Câmera parada, uma única janela, uma única
distância, apenas simulação. `room_frame_blue` nunca entrou no campo de visão,
então a segunda janela continua sem medida. A pose de bancada vem de
`set_entity_state`, não de voo: o salto quebra o cuVSLAM, então `odom` naquele
run não vale — o avaliador compara em `LinkStates`, que é imune a isso. Nada disso valida o ZED real, e
nenhum número aqui autoriza travessia.
