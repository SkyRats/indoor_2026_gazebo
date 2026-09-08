# Código fora do fluxo operacional

Nada aqui está no build: o `COLCON_IGNORE` deste diretório mantém a árvore
inteira fora do `colcon`. Nada aqui deve ser executado diretamente — os
contratos antigos publicam comando de voo sem arbitragem nem veto de
segurança, que é exatamente o que a arquitetura atual impede.

**Nenhum algoritmo daqui foi considerado morto.** Estar arquivado é sobre
contrato, não sobre qualidade. O motivo de cada item e o caminho para promover
um comportamento de volta estão em:

- [`docs/code_inventory.md`](../../docs/code_inventory.md) — classificação item a item
- [`docs/adr/0006-tratamento-de-codigo-legacy.md`](../../docs/adr/0006-tratamento-de-codigo-legacy.md) — o critério
- [`docs/migration.md`](../../docs/migration.md) — o que substituiu o quê

Em resumo: `gate_mission`, `blue_gate_traverse`, `blue_gate_detector` e
`point_to_point_nav` publicavam direto em `/ap/cmd_vel`; os launches antigos
subiam o `vision_pose_bridge` duas vezes; e o `iris_with_depth_cam` virou
duplicata do modelo do drone, que agora é gerado a partir do perfil da
execução.

Promover exige publicar proposta com TTL em `/autonomy/proposals/*`, mover os
parâmetros para o schema com evidência de cada valor, e acrescentar teste de
comportamento.
