# ADR 0024 — O circuito termina em pouso de precisão sobre um ArUco do fim das passagens

**Status:** aceito, com um voo de evidência · **Data:** 19/set/2026
**Estende:** [ADR 0019](0019-circuito-da-missao-1-por-bastoes.md), [ADR 0022](0022-arena-cotada-e-varredura-do-circulo-das-caixas.md), [ADR 0023](0023-arena-gerada-do-rulebook-v5-e-entrada-lateral.md)

## Contexto

Depois de soltar o cone o circuito pousava no lugar. A arena do Rulebook V5
tem dois ArUcos 5×5 de 0,80 m fixos no fim das passagens laterais (ids 2 e 3),
e o pedido é terminar a missão pousando sobre um deles, qualquer um. Havia
código de referência em dois repositórios da equipe:
`outdoor_2026/shared/navigation/precision_landing.py` (branch
`shared/precision-landing`) e `indoor_2026` (branch `aruco-landing`).

## Decisão

1. **Percepção:** `perception/aruco_detector` detecta marcadores 5×5 na câmera
   inferior e publica `/perception/aruco`. Os marcadores da arena têm só 10 %
   de margem branca; no piso cinza o quadrado da margem e o do marcador viram
   dois candidatos quase coincidentes e o OpenCV, com
   `minMarkerDistanceRate` padrão (0,05), descarta o de dentro. Com 0,02
   detecta (0 de 6 → 6 de 6 sobre a textura da arena).
2. **Comportamento `precision_land`**, último elo do circuito, no mesmo molde
   dos demais (propõe, nunca comanda, nunca troca modo). Da referência vieram
   a conversão pixel → metros pela altura e o **cone de descida** (só desce
   enquanto o erro for menor que `cone` × altura). Estágios: espera o bastão
   (**cone solto**, `hotbox_handover_complete`), vai por odometria ao marcador
   **mais próximo**, centraliza pela câmera descendo, e a `commit_height`
   (0,90 m) **trava a posição do marcador em odom** — a câmera de 90° deixa de
   enquadrar 0,80 m abaixo de ~0,8 m — e desce até `land_height` (0,35 m).
   O LAND é de quem voa a missão.
3. **Os marcadores são conhecidos em relação à pose de decolagem**, que o
   `course_entry` trava e passa a publicar (`origin`, com a guinada): o frame
   `odom` não tem os eixos do mundo, e nenhum comportamento lê verdade do
   simulador.
4. **`hotbox_seek.handover`**: com sucessor, `done` cala em vez de propor
   zero, porque os dois publicam na mesma fonte.
5. **Perfil novo `sim_m3_circuit_land`**, que estende o `sim_m3_circuit`
   validado sem alterá-lo. O avaliador mede o toque pela verdade do Gazebo
   contra o centro do marcador escolhido; PASS até 0,20 m.

## Evidência

Run `20260919T210059`, `sim_m3_circuit_land`: circuito completo PASS, cone na
caixa quente, marcador id 2 adquirido a 1,5 m, posição travada a 0,90 m com
2 cm de erro visual, toque a **0,089 m** do centro do marcador, pouso
confirmado. É um voo: repetibilidade e o marcador da direita (id 3) ainda não
foram medidos. A plataforma de pouso móvel (id 1) continua fora do circuito.
