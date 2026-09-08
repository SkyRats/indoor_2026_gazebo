# Documentação arquivada

Estes arquivos **não são fonte operacional**. Estão aqui como histórico da
sessão que precedeu a migração, e podem contradizer o sistema atual: comandos,
caminhos e nomes de nó mudaram.

| arquivo | o que substituiu |
|---|---|
| `TUTORIAL_LAUNCH.md` | [setup.md](../setup.md) e [runbook.md](../runbook.md) |
| `HISTORICO_SESSAO.md` | [adr/](../adr/) para as decisões, [troubleshooting.md](../troubleshooting.md) para os erros |
| `NAVEGACAO_PONTO_A_PONTO.md` | o `point_to_point_nav` está em `archive/legacy/`; ver [migration.md](../migration.md) |
| `arena_layout.png` | figura da arena V3; ver [rulebook_v4_audit.md](../rulebook_v4_audit.md) |

O que era conhecimento útil foi promovido antes do arquivamento — em especial
as causas dos erros silenciosos (quaternion `[0,0,0,0]`, `use_sim_time`
incoerente, baseline estéreo zerada, EKF sem origem), que estão em
[troubleshooting.md](../troubleshooting.md) com o sintoma exato.
