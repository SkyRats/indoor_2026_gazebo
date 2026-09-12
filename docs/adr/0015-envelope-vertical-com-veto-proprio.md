# ADR 0015 — Envelope vertical, com veto próprio

**Status:** aceito · **Data:** 12/set/2026
**Estende:** [ADR 0002](0002-publisher-unico-de-comando.md) e
[ADR 0014](0014-frenagem-na-direcao-do-movimento.md)

## Problema

O `safety_shield` e o `vehicle_command_bridge` exigiam `vz == 0.0` como
**condição de aceite da proposta inteira**. Uma proposta com componente
vertical não era podada: era descartada por completo, e a correção lateral que
ia no mesmo pacote morria junto.

Isso bastou para a Missão 1 até aqui, porque a janela azul está numa altura
fixa e a altura ficou com o autopiloto. Não basta para a barra vermelha, que
exige **subir em voo** para passar por cima.

## Por que não era só apagar a condição

A recusa não era arbitrária. O eixo horizontal tem uma história de segurança
completa — LiDAR 2D, `stopping_distance`, veto por corredor (ADR 0014) — e o
eixo vertical não tinha **nada**:

| direção | o que media | o que vetava |
|---|---|---|
| horizontal | LiDAR 2D no corredor de avanço | frenagem contra distância |
| para baixo | `/range/down`, não consumido pelo shield | nada |
| para cima | nada | nada |

Liberar `vz` sem medir seria proteger um eixo e ignorar outro, em silêncio.

## Decisão

`vz` passa a ser aceito, com **limite próprio e veto próprio**.

**Descida** — o rangefinder mede diretamente a distância ao que está embaixo,
e vale a mesma frenagem do horizontal: `height > parada(|vz|) + radius`.
Simétrico com o corredor lateral, com o sensor certo para o eixo.

**Subida** — nada mede para cima, então o teto vem do perfil
(`max_altitude`), comparado com a altitude da odometria. É a única proteção
que existe nesse sentido, e por isso é uma cota versionada com procedência,
não um valor de código.

**Velocidade** — `max_climb_rate` no shield e repetido no bridge, do mesmo
jeito que `max_speed`: barreira redundante, por decisão e não por acaso.

**Sem leitura recente não há movimento vertical.** Rangefinder velho ou
odometria velha recusam subida e descida — invariante 3, condição desconhecida
é insegura.

O bridge fica só com o teto de velocidade. Quem julga o que há embaixo e acima
é o shield, que tem rangefinder e odometria; repetir o julgamento no bridge com
menos informação daria duas respostas para a mesma pergunta.

## De onde vem o teto de 2,50 m

O rulebook diz que as alturas das barras são "ajustáveis" e **não dá valor**.
A melhor evidência disponível está no próprio asset: os postes da barra
vermelha têm topo em **z = 2,00 m**, e a barra não pode ser presa acima do
poste que a sustenta.

`2,00 + 0,50 = 2,50 m`, com meio metro de folga sobre o caso mais alto
possível, e bem abaixo dos 4 m da gaiola. Se o V4 trouxer a cota real das
barras, esta é a primeira linha a revisar.

## O que não muda

Publisher único de `/ap/cmd_vel`, prioridade por origem, preservação do
carimbo, veto por frenagem horizontal, cadeia calada até a primeira proposta.
O `window_traverse` continua propondo `vz = 0`: a janela está numa altura fixa,
e pedir subida ali seria complexidade sem motivo — há teste para isso.

## Reforço

`test_safety_regressions.py` cobre os quatro casos: zero sempre passa e
excesso de velocidade nunca passa; descida exige espaço medido pelo
rangefinder; subida para abaixo do teto do perfil; e sem leitura recente não
há movimento vertical em nenhum sentido.

## Limites

Nada disto voou. O veto vertical foi verificado por teste unitário, não por
uma subida real. E permanece uma assimetria honesta: para baixo há medida,
para cima há apenas um número de perfil — se a arena real tiver estrutura
suspensa abaixo de 2,50 m, o teto não a enxerga.
