# Invariantes do projeto

Regras que uma alteração futura — humana ou de IA — **não pode** quebrar. Cada
uma existe porque o problema correspondente já aconteceu neste repositório.
Onde há teste, o nome está citado: prefira quebrar o teste a quebrar a regra em
silêncio.

Contexto de cada decisão: [docs/adr/](docs/adr/).

## Comando

1. **Só `vehicle_command_bridge` publica em `/ap/cmd_vel`.** Comportamento
   publica proposta em `/autonomy/proposals/*`, nunca comando.
   → `test_architecture_invariants.py::test_only_the_vehicle_bridge_publishes_ap_cmd_vel`
2. **Toda proposta tem origem, carimbo, TTL e prioridade.** Comando vencido não
   continua valendo, e nenhum nó adiante renova o carimbo de outro.
   → `test_command_contract.py`
3. **Condição desconhecida é insegura.** Nó da cadeia nasce em `HOLD` e só sai
   com `/autonomy/state` `NOMINAL` recente. Supervisor calado equivale a não.

## Configuração

4. **Parâmetro público só existe em perfil versionado**, declarado no
   `config/schema.yaml` com unidade, faixa, impacto de segurança e evidência do
   valor. Sem default de algoritmo em código ou argumento de launch.
   → `test_profiles.py`
5. **Um valor só vira público se precisar variar** por hardware, cenário ou
   experimento. Constante interna continua constante.
6. **Toda opção pública é documentada.** `docs/configuration.md` é gerado do
   schema. → `test_configuration_doc.py`
7. **Nome de parâmetro removido entra na tabela de migração**, para que um
   perfil antigo dê erro explicando, em vez de ser ignorado.

## Estrutura

8. **Bringup não contém algoritmo.** Só composição, perfis e health checks.
   → `test_architecture_invariants.py::test_bringup_contains_no_control_or_perception_logic`
9. **`imav_sim` não depende da autonomia; `imav_localization` não depende de
   missão.** → mesmos testes
10. **Um recurso, um dono.** Um nó sobe de um lugar só; um tópico tem um
    produtor só. → `test_only_one_launch_file_starts_the_external_nav_bridge`
11. **Só um backend publica a odometria canônica.** O backend selecionado
    entra por `/localization/backend/odom`; somente `odometry_adapter` publica
    `/localization/odom` e `odom -> base_link`. `external_nav_bridge` consome
    apenas essa interface. RTAB-Map global publica somente `map -> odom`.
12. **`vendor/` não é editado à mão.** Atualização pelo upstream, com commit
    registrado. → `vendor/ardupilot_msgs/UPSTREAM.md`
13. **Nenhum caminho absoluto de máquina em arquivo versionado.**
    → `test_no_absolute_home_paths_in_versioned_files`
14. **Não existe cópia ativa e arquivada do mesmo nó.**
    → `test_no_active_copy_of_an_archived_node_remains`

## Novo código

15. **Todo script novo precisa de entry point, teste ou justificativa** no
    [inventário](docs/code_inventory.md). → `test_every_entry_point_resolves_to_a_real_function`
16. **Todo nó novo declara entradas, saídas e condição de saúde**, e entra na
    lista de tópicos obrigatórios do `health_supervisor` se for crítico.
17. **Nada de implementação falsa.** Um módulo vazio com o contrato no
    docstring é melhor que um placeholder que aparenta funcionar.

## Processos

18. **Nunca `pkill`, nunca `pkill -f`.** Encerramento por PID ou grupo de
    processos da execução registrada. Outra sessão na mesma máquina não pode
    ser afetada. → `test_run_ownership.py`
19. **Sincronização por condição observável, não por `sleep`.** Portões
    esperam tópico, sessão DDS, TF ou estado do supervisor.
20. **Processo crítico que morre derruba a pilha.** Meia pilha de pé é pior que
    nada de pé, porque parece saudável.
21. **Todo comando de shell passa por `rtk`.** `rtk <comando>` condensa a
    saída e poupa contexto; vale para a sessão principal e para todo
    subagente. Se a saída condensada vier inutilizável (vazia quando havia
    saída, contradizendo o código de saída, truncada sem caminho de
    recuperação), repetir uma vez com `rtk proxy <comando>`.

## Evidência

21. **Nada é "validado" sem teste real.** Se não foi executado, o texto diz que
    não foi. Smoke test incompleto sai com código 2, e **2 não é sucesso**.
22. **Toda execução registra com que configuração e versões rodou**, em
    `artifacts/runs/<id>/`.

## Antes de mudar arquitetura

Leia [docs/architecture.md](docs/architecture.md) e o ADR correspondente. Se a
mudança contraria um ADR, o caminho é escrever um ADR novo que o supere — não
alterar o código e deixar o documento antigo mentindo.
