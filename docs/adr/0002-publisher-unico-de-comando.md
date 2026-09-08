# ADR 0002 — Um único publisher de `/ap/cmd_vel`

**Status:** aceito · **Contexto:** fundação IMAV 2026

## Problema

`gate_mission`, `blue_gate_traverse` e `point_to_point_nav` publicavam **os
três** direto em `/ap/cmd_vel`. Com dois deles no ar ao mesmo tempo, o
ArduPilot recebia comandos alternados de fontes que não sabiam uma da outra.
Não havia prioridade, não havia veto, e não havia como saber quem tinha mandado
o último comando.

## Decisão

Só `vehicle_command_bridge` publica em `/ap/cmd_vel`. Comportamento publica
**proposta**, não comando:

    /autonomy/proposals/*  →  command_arbiter  →  safety_shield  →  vehicle_command_bridge  →  /ap/cmd_vel

Toda proposta carrega origem, carimbo, TTL, prioridade, frame e modo. O arbiter
escolhe por prioridade (`emergency` > `recovery` > `precision` > `navigation` >
`legacy`) e **preserva o carimbo original**, para que nenhum nó adiante consiga
renovar um comando vencido.

## Reforço

A regra é verificada em três lugares, porque escrita num documento ela já foi
quebrada uma vez:

1. `tests/unit/test_architecture_invariants.py` percorre a AST de todo o `src/`
   e falha se qualquer outro arquivo criar esse publisher;
2. `vehicle_command_bridge` checa `count_publishers('/ap/cmd_vel') == 1` em
   tempo de execução e **para de publicar** se não for;
3. `health_supervisor` vai para `HOLD` no mesmo caso, e o smoke test falha.

## Consequências

- Promover um comportamento arquivado exige reescrevê-lo como proposta.
- Existe um ponto único onde limitar velocidade, vetar por obstáculo e cortar
  comando vencido — em vez de N pontos que precisariam concordar.
- Um nó experimental não consegue mais "só testar rapidinho" mandando comando
  direto.
