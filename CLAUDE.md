# Instruções para o Claude Code neste repositório

As regras do projeto estão em [AGENTS.md](AGENTS.md); leia-o antes de qualquer
mudança. Este arquivo só acrescenta o que é específico da ferramenta.

## Shell: `rtk` em todo comando

Todo comando de shell — na sessão principal e em todo subagente lançado por
ela — é executado como `rtk <comando>` (ex.: `rtk git status`,
`rtk python3 -m pytest -q tests/unit/test_x.py`). O `rtk` condensa a saída
mantendo o sinal e poupa contexto. Se a saída condensada vier inutilizável
(vazia quando havia saída, contradizendo o código de saída, truncada sem
caminho de recuperação), repetir uma única vez com `rtk proxy <comando>`.

Ao lançar um subagente, incluir esta regra no brief.

## Simulação

- Sempre com GUI: `rtk ./tools/imav sim --profile <perfil> --gui true`, com
  `DISPLAY` e `XAUTHORITY` do X ativo exportados; o usuário acompanha pela tela.
- Ambiente: `source <(./tools/imav env)` antes de qualquer `ros2`/`pytest`.
- Testes: só os arquivos afetados, nunca a suíte inteira sem pedido.
