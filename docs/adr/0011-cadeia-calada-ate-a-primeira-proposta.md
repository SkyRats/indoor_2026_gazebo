# ADR 0011 — A cadeia fica calada até a primeira proposta

**Status:** aceito · **Data:** 12/set/2026
**Estende:** [ADR 0002](0002-publisher-unico-de-comando.md), sem mudar o
publisher único nem o contrato de proposta

## Problema

Os três estágios da cadeia publicavam incondicionalmente: sem proposta válida,
o arbiter emitia o envelope de emergência, o shield repassava e o
`vehicle_command_bridge` mandava zeros para `/ap/cmd_vel` a 20 Hz. A intenção
era boa — *sem comando significa pare*.

Só que em GUIDED um setpoint de velocidade tira o ArduPilot do sub-modo de
decolagem. **Medido:** `/ap/mode_switch` aceito, `/ap/arm_motors` aceito,
`/ap/experimental/takeoff` retornando `true` — e o veículo parado a 0,133 m de
altitude, com 1093 amostras de verdade confirmando que ele nunca saiu do chão,
enquanto `ros2 topic hz /ap/cmd_vel` mostrava 20,0 Hz de zeros.

O fluxo de zeros não estava protegendo nada: estava cancelando a decolagem.

## Decisão

Cada estágio da cadeia **não publica nada até receber a primeira entrada**.
Depois dela, publica sempre, zeros inclusive.

| estágio | fica calado até |
|---|---|
| `command_arbiter` | a primeira mensagem em `/autonomy/proposals/*` |
| `safety_shield` | a primeira em `/autonomy/cmd_selected` |
| `vehicle_command_bridge` | a primeira em `/autonomy/cmd_safe` |

A regra é a mesma nos três, e é uma frase só: *antes da primeira entrada a
cadeia não tem autoridade; depois, nunca mais a devolve.*

E, no comportamento, **propor zero não é a mesma coisa que não propor**. O
estágio `hover` do `window_traverse` não publica proposta nenhuma, justamente
para que a decolagem seja do autopiloto. Pedir zero seria reivindicar o
controle para mandar ficar parado.

## Por que isto não enfraquece o envelope

A janela sem "pare" positivo é exatamente aquela em que a cadeia ainda não
assumiu — o veículo está no chão ou sendo levado ao ar pelo próprio
autopiloto, que é quem tem autoridade ali. A partir do instante em que um
comportamento pede qualquer coisa, o fluxo de 20 Hz existe e não para mais:
TTL vencido, supervisor calado, obstáculo perto ou proposta fora do envelope
continuam todos resultando em zero publicado, como antes.

O que **não** muda: publisher único de `/ap/cmd_vel`, prioridade por origem,
preservação do carimbo, veto por frenagem, e `HOLD` como estado inicial.

## Reforço

`test_the_chain_is_silent_until_a_behaviour_speaks_and_never_again_after`
verifica os dois lados: nada publicado antes da primeira proposta, e
publicação mantida depois que a entrada some.

## Consequências

- Uma decolagem por `/ap/experimental/takeoff` funciona com a pilha inteira no
  ar, o que torna o teste de voo roteirizável em vez de manual.
- Um comportamento que queira apenas observar deve não publicar, e não
  publicar zero. Isso vira parte do contrato de comportamento.
- Ninguém pode concluir "a cadeia está viva" só por ver `/ap/cmd_vel`
  silencioso antes do primeiro pedido; o `health_supervisor` continua sendo a
  fonte de saúde.
