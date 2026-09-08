# ADR 0006 — Código incerto é isolado, não apagado

**Status:** aceito · **Contexto:** fundação IMAV 2026

## Problema

Havia cinco entry points, alguns experimentais, sem nada distinguindo o que
pertencia ao fluxo padrão do que tinha sido tentativa. Apagar destruiria
trabalho que talvez volte; deixar como estava mantinha código ativo publicando
nos mesmos tópicos que a arquitetura nova.

## Decisão

Classificação registrada em [code_inventory.md](../code_inventory.md), a partir
de `setup.py`, imports, launches, testes, documentação e contratos de tópico —
não de busca textual, que não vê carregamento dinâmico do ROS.

- **DEAD** (sem chamador, entry point, launch, teste nem propósito) pode ser
  removido; o Git guarda o histórico.
- **Incerto, experimental ou legado** vai para `archive/legacy/`, com
  `COLCON_IGNORE` — fora do `src/`, fora do build, e portanto incapaz de subir
  por engano.
- **Não pode existir cópia ativa e arquivada** publicando os mesmos tópicos.
  Testado.

## O que foi arquivado, e por quê

`gate_mission`, `blue_gate_traverse` e `blue_gate_detector`: publicavam direto
em `/ap/cmd_vel`, o que é exatamente a invariante do [ADR 0002](0002-publisher-unico-de-comando.md).
`point_to_point_nav`: mesmo motivo, e o A* 2D não representa a arquitetura
final. `iris_with_depth_cam`: virou duplicata do modelo gerado por perfil.

**Nenhum algoritmo foi declarado morto.** Estar arquivado é sobre contrato, não
sobre qualidade.

## Como promover

1. reescrever para publicar proposta com TTL em `/autonomy/proposals/*`;
2. remover o publisher direto de `/ap/cmd_vel`;
3. mover os parâmetros para o schema, com evidência de cada valor;
4. acrescentar teste de comportamento;
5. atualizar o inventário.

## Consequências

- `colcon build` não vê `archive/`.
- O que está no `src/` está no fluxo padrão — sem exceção a memorizar.
- `archive/legacy/README.md` explica por que cada coisa está lá.
