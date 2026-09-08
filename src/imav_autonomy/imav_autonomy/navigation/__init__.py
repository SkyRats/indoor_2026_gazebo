"""Navegacao: de onde estou para onde quero, com prioridade `navigation`.

Ainda vazio de proposito. Publica propostas em /autonomy/proposals/navigation
com TTL curto (ver imav_autonomy.vehicle.contracts). A prioridade mais baixa
da cadeia: qualquer proposta de precisao, recuperacao ou emergencia ganha.

O A* 2D antigo esta em archive/legacy e nao foi promovido: ele publicava
direto em /ap/cmd_vel e nao tem teste de comportamento.
"""
