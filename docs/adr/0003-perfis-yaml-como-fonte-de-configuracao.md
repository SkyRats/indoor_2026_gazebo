# ADR 0003 — Perfis YAML são a fonte de configuração

**Status:** aceito · **Contexto:** fundação IMAV 2026

## Problema

O mesmo valor aparecia em quatro lugares: default no `declare_parameter`,
argumento de launch, YAML e linha de comando escrita na documentação. Ninguém
conseguia dizer qual tinha valido numa execução, e mudar um limite exigia
achar as quatro cópias.

## Decisão

Existe **um** valor por parâmetro, e ele mora num perfil versionado.

- `config/schema.yaml` declara todo parâmetro público com tipo, unidade,
  significado, faixa, impacto de segurança e evidência do valor.
- `config/profiles/base.yaml` tem a lista completa; os outros perfis declaram
  `extends:` e escrevem **só o que muda**.
- Os nós declaram os parâmetros como `read_only`.
- O launch de topo expõe só argumentos de alto nível (`profile`, `gui`,
  `world`, `localization_mode`, `mission`, `use_sim_time`), e toda sobrescrita
  é gravada em `overrides.json`.

Um parâmetro só é público se precisar variar por hardware, cenário ou
experimento. Constante interna continua constante.

## Validação

Perfil inválido não sobe nada: parâmetro desconhecido, valor fora da faixa ou
das opções, tipo errado, **chave duplicada no YAML**, seção obrigatória
ausente, seção de simulação num perfil de hardware e herança circular são
erros. Nome antigo produz erro citando o substituto, em vez de ser ignorado.

## Consequências

- `docs/configuration.md` é **gerado** do schema, com teste que falha se ficar
  desatualizado — documentação de parâmetro que mente é pior que nenhuma.
- Cada execução grava `profile_resolved.yaml`: "com que configuração isso
  passou?" tem resposta.
- Acrescentar um parâmetro custa uma entrada no schema, com evidência do valor.
  É de propósito: o atrito é o que impede a volta das dezenas de parâmetros
  sem procedência.
