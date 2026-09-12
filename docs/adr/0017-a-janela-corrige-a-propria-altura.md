# ADR 0017 — A janela corrige a própria altura

**Status:** aceito · **Data:** 12/set/2026
**Supera:** a cláusula do [ADR 0015](0015-envelope-vertical-com-veto-proprio.md)
que mantinha `window_traverse` propondo `vz = 0`; o resto do 0015 continua
valendo integralmente

## Problema

O `window_traverse` recusa avançar com erro vertical fora da tolerância — e
**não tinha como corrigir esse erro**. Propunha `vz = 0` em toda proposta, por
decisão, e deixava a altura com o autopiloto.

Isso não é uma inconsistência teórica. É um travamento, medido em pilha limpa:

| | |
|---|---|
| decolagem pedida | 1,60 m |
| altura pairada (verdade do Gazebo) | **1,817 m** |
| centro da janela | 1,600 m |
| erro vertical | **0,217 m** |
| tolerância | 0,080 m |
| estágios alcançados | `hover`, `align` — e parou |
| notas | `ALTURA_FORA`, `ALTURA_FORA_ODOM`, `JANELA_PERDIDA` |

O veículo enxergou a janela, entrou em `align`, disse `ALTURA_FORA` e ficou
ali até o ensaio estourar. Não havia saída: o único atuador que resolveria
estava proibido no próprio comportamento.

## Por que isso passou despercebido

Duas execuções atravessaram a janela inteira, e as duas pairaram a **1,613 m**
— erro de 13 mm, dentro da tolerância. A diferença entre atravessar e travar
era **onde a decolagem por acaso parava**, e não nada que o código decidisse.
Uma taxa de sucesso que dependia de sorte foi lida como um comportamento que
funcionava.

## Por que a proibição existia

Não era arbitrária. Quando o `window_traverse` foi escrito, o
`vehicle_command_bridge` **descartava em silêncio** qualquer proposta com
componente vertical. Propor subida não teria elevado o veículo: teria anulado
junto a correção lateral que ia no mesmo pacote. Zero literal era a escolha
certa naquele contrato.

O [ADR 0015](0015-envelope-vertical-com-veto-proprio.md) mudou o contrato —
`vz` passou a ser aceito, com limite próprio (`max_climb_rate`) e veto próprio
(rangefinder para descer, cota de perfil para subir). A cláusula do 0015 que
manteve a janela em `vz = 0` foi conservadorismo razoável na hora, e está
errada: descreve o comportamento como se a altura fosse fixa, quando o que é
fixo é a **janela**, e é o veículo que precisa chegar até ela.

## Decisão

Nos estágios `align` e `approach`, `window_traverse` propõe correção vertical
proporcional ao deslocamento medido até o centro da janela, limitada por
`max_vertical_speed` — o mesmo formato da correção lateral, com o mesmo ganho,
sobre metros e não sobre ângulo.

**Dentro do vão a altura congela.** Na travessia `vz` volta a ser zero
literal: a correção serve para *chegar* na altura certa, e mexer nela no
trecho cego, com 133 mm de folga por lado, só gastaria orçamento.

**O veto de avanço não muda.** Erro vertical fora de tolerância continua
zerando `vx`, em todos os estágios, inclusive na travessia. O que muda é que
agora existe quem feche esse erro.

## O que protege

Nada de novo. `max_vertical_speed = 0,25 m/s` fica abaixo do
`max_climb_rate = 0,40` do escudo — proposta acima do teto seria recusada
inteira, junto com a correção lateral. Descer continua exigindo espaço medido
pelo rangefinder, subir continua limitado pela cota de perfil, e leitura velha
continua recusando movimento vertical nos dois sentidos.

## Limites

Isto não voou ainda. O travamento foi medido; a correção foi verificada por
teste unitário, não por uma travessia.

E permanece uma dependência não resolvida: a altura pairada depende de onde a
decolagem do autopiloto para, que variou entre 1,613 m e 1,817 m nas execuções
observadas. Este ADR faz o comportamento absorver essa variação em vez de
travar com ela — não a elimina.
