"""Manobra de precisao: travessia de vao estreito e pouso, prioridade `precision`.

Ainda vazio de proposito. Ganha da navegacao porque, uma vez comprometido com
uma abertura, corrigir rota generica e pior que terminar a manobra.

A folga de uma abertura vem de imav_autonomy.safety.braking_model.clearance:
abertura - envelope - 2*margem. Folga nao positiva quer dizer que a passagem
nao existe para este drone, mesmo que o centro dele caiba.
"""
