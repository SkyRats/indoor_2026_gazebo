# ADR 0008 — Percepção RGB-D de passagens

**Status:** aceito para protótipo de observação · **Data:** 12/set/2026

## Decisão

OpenCV identifica a moldura azul e estima a pose planar com IPPE usando
calibração e dimensões conhecidas. A dimensão do PnP é a **borda interna da
moldura pintada**, que é o que a imagem mostra; o **vão passável** atrás dela
é outro número, e só ele entra em checagem de folga. São dois parâmetros
distintos no perfil porque trocá-los escala a pose ao longo do raio. Profundidade válida da moldura verifica a
pose; a profundidade no centro do vão pertence ao fundo e não localiza a
janela. Dados inválidos permanecem desconhecidos. PnP sem suporte de depth
pode ser mostrado, mas não constitui confirmação geométrica para voo.

Um nó de estéreo gera depth `32FC1` em metros a partir das imagens simuladas,
sem acessar o z-buffer. No hardware, remapeamentos conectam a imagem
retificada, depth e confiança do wrapper ZED ao mesmo detector. `CameraInfo`
deve corresponder à resolução e ao frame óptico das imagens.

As observações preservam o timestamp do sensor. TF é consultada nesse
instante; transformações mais recentes não substituem uma TF ausente.
O rastreamento temporal associa poses em `odom` e expira observações antigas.

## Escopo e segurança

O perfil `sim_m1_perception` habilita o protótipo. Nenhuma proposta de movimento
é produzida. Marcadores de entrada e saída são sugestões geométricas, não
certificados de espaço livre: falta verificar o volume completo do corredor.
Percepção não entra no supervisor de voo como requisito enquanto não houver
consumidor de controle. Morte de processo segue o encerramento do launch.

O cuVSLAM continua sendo o único backend de localização. Identificação de
janela não injeta pose no autopiloto. Esta decisão estende os ADRs 0003, 0005
e 0007, sem substituir seus contratos.

## Validação

Testes com projeções conhecidas, depth inválido/fundo, sincronismo e TF; teste
real do Gazebo com imagem de diagnóstico, markers e erro contra geometria do
simulador; benchmark da odometria com percepção ativa. Ground truth é entrada
exclusiva do avaliador, nunca do detector. Hardware exige validação própria.

Executado: RMSE de 0,035 m, normal a 1,34° e 100% das observações confirmadas
por profundidade, com câmera parada a 2,84 m de uma janela; odometria manteve
30,27 Hz contra 30,75 Hz sem percepção. Números, limites e o resíduo de escala
que sobra em [docs/mission1_perception.md](../mission1_perception.md).
