"""Percepcao: de sensor bruto para obstaculo, alvo ou marcador.

Ainda vazio de proposito. O contrato ja esta fixado para quando houver
implementacao: percepcao NAO publica comando de voo e NAO fala com o
ArduPilot. O que ela produz vira proposta em imav_autonomy.navigation ou
imav_autonomy.precision, que publicam em /autonomy/proposals/*.

Entra aqui: detector de vao, detector de marcador, agregacao de /scan.
Nao entra aqui: nada que assine /ap/cmd_vel.
"""
