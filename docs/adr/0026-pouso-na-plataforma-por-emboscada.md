# ADR 0026 — Pouso na plataforma móvel por emboscada: esperar parado e deixar o prato vir

**Status:** aceito, com voos de evidência nos modos 1 e 2 · **Data:** 20/set/2026
**Estende:** [ADR 0025](0025-pouso-na-plataforma-movel.md)

## Contexto

O ADR 0025 pousa **acompanhando** o prato: mede a velocidade dele, usa-a como
*feed-forward* e prevê onde ele estará durante a descida cega. Funciona, mas é
muita coisa para dar errado num alvo que o rulebook descreve por completo: anda
a 0,1 m/s, em linha reta, 1 m para lá e 1 m para cá. A proposta da equipe foi a
inversa: **achar o prato, ficar parado perto, esperar ele voltar para baixo do
veículo e desligar o motor** — quem faz o encontro é o prato.

## Decisão

1. **`precision_land.platform_strategy`** (`follow` | `ambush`). `follow` é o
   ADR 0025, intocado. `ambush` é este. Perfis novos
   `sim_m3_circuit_platform_ambush` (modo 1) e
   `sim_m3_circuit_platform_pitch_ambush` (modo 2).
2. **Espera parado, no alto.** A câmera de 90° só enquadra o marcador inteiro
   acima de ~0,7 m do prato; esperar a 0,33 m seria esperar cego. O veículo
   segura por odometria um **ponto fixo do curso** a `ambush_height` (0,96 m
   sobre o prato), de onde vê o marcador desde ~6 s antes de ele passar. A
   coordenada transversal do ponto é a medida (o prato não anda de lado); a
   longitudinal, no modo 1, é o meio do curso, longe das duas pontas.
3. **Desce cronometrado.** Com o prato se aproximando, o tempo até o centro
   dele passar por baixo é distância ÷ 0,1 m/s, descontada a **idade da
   imagem**. Quando esse tempo iguala o da descida (rampa do ADR 0025 +
   `DESCENT_LAG_S` + `touchdown_lead_s`), a descida é largada. O trecho cego é
   só ela (~3–4 s), sem inversão de sentido no meio e sem depender de onde a
   odometria acha que o trilho está.
4. **Entrega na hora, não na altura.** Em `land_height` o veículo espera parado
   e só entrega (`done`) `touchdown_lead_s` antes do instante previsto. Chegar
   cedo custa espera; chegar tarde perde a passagem.
5. **Não se corta motor no escuro.** Se o rangefinder saltar 0,25 m acima do
   menor valor já lido na descida, é o piso: o prato não veio. Se a hora passar
   sem o veículo estar na altura, idem. Nos dois casos (`PASSAGEM_PERDIDA`) sobe
   e espera a próxima passagem (10 s depois).
6. **Prato que arfa (modo 2): o ponto de espera é onde o prato estará
   nivelado.** O toque precisa de prato embaixo **e** nivelado no mesmo
   instante, e no meio do curso isso pode nunca acontecer: com 8 s de pitch e
   10 s entre passagens, o prato cruza o meio sempre a ±10,6°. Então, medida a
   fase do pitch (`platform_tilt`), escolhe-se o primeiro instante de nível que
   dê tempo de chegar e descer e que caia longe das pontas, e o ponto de espera
   é a posição prevista do prato nesse instante. Ao vivo, a descida só é largada
   se a passagem vista pela câmera coincidir com o nível previsto em ±0,3 s;
   senão replaneja.
7. **`platform_tilt` tolera buracos.** Parado sobre o curso, o marcador sai do
   quadro nas pontas por segundos. Cruzamentos por zero não são interpolados
   através de buracos > 0,5 s, o filtro recomeça depois deles, o atraso do
   filtro é descontado, e um intervalo que engoliu um cruzamento conta como dois
   meios períodos.
8. **`marker_size_m` é o quadrado preto, não a placa.** O detector mede o
   quadrado do marcador: 0,639 m nas texturas da arena (margem branca de 10 %),
   não 0,80 m. Com 0,80 toda distância pela câmera saía 25 % maior. Centrando
   isso some — por isso o ADR 0024/0025 nunca viu —, mas a emboscada usa a
   distância até o prato e tocava ~0,5 s atrasada, com o prato 5–8 cm adiante.
   Corrigido nos perfis da plataforma (`marker_size_m` 0,64, com
   `commit_height` e `ambush_height` reescritos para as mesmas alturas reais).
   Os perfis dos ArUcos laterais não foram mexidos.

## Evidência

Circuito completo em todos (entrada lateral → obstáculos → cone na caixa quente
→ volta → pouso), `sitl_gps`. Distância do veículo ao centro do prato, pela
verdade do Gazebo.

| run | modo do prato | resultado | ao centro | observação |
|---|---|---|---|---|
| `20260920T083202` | 1 | PASS | 0,073 m | escala 0,80 e sem descontar a idade da imagem: prato 7 cm adiante no toque |
| `20260920T083633` | 1 | PASS | 0,106 m | idem |
| `20260920T084226` | 2 | PASS | 0,055 m | idade da imagem descontada; prato a 0,3° no toque |
| `20260920T084640` | 2 | PASS | 0,074 m | idem |
| `20260920T085243` | 1 | PASS | **0,034 m** | `marker_size_m` 0,64 |
| `20260920T085654` | 2 | PASS | 0,088 m | toque a 2,3 cm e ≈ 1° de prato; o resto é o veículo assentando no prato que inclina |
| `20260920T091130` | 2 | PASS | 0,055 m | medido 10 s depois do corte (0,034 m com 1 s): ficou em cima um ciclo inteiro de pitch |
| `20260920T091613` | 1 | PASS | 0,048 m | medido 10 s depois do corte |

Oito de oito. Regressão da estratégia `follow` com a escala corrigida e a medida
de 10 s: `20260920T090137` (modo 1) PASS a 0,019 m; `20260920T090626` (modo 2)
PASS a 0,118 m (0,103 m com 1 s).

São poucos voos: mostram que funciona e que não é pior que acompanhar; não
medem taxa de sucesso.

## Consequências e limites

- O toque acontece com **0,1 m/s de velocidade relativa** (o prato anda, o
  veículo não). Com atrito 1,0 no prato simulado ele assenta sem escorregar de
  forma mensurável; num prato real liso isso precisa ser visto.
- A espera custa até ~10 s por passagem no modo 1 e pode custar mais de uma
  passagem no modo 2 (nem todo instante de nível cai num ponto bom do curso).
- O modo 2 depende do modelo do curso (centro nominal pela odometria + 1 m de
  curso) para escolher o ponto de espera; a conferência ao vivo protege o toque,
  não o tempo gasto. Com VIO e deriva grande o replanejamento pode se repetir.
- Valem os limites do ADR 0025 para o toque: queda de ~0,14 m com motor cortado
  por quem voa a missão, só no simulador.
