"""Missao: sequencia comportamentos e guarda a acao discreta de payload.

Missao NAO publica velocidade — nem proposta, nem comando. Movimento continua
em navigation, precision e safety. A soltura do cone e uma acao discreta e so
e encaminhada ao atuador depois das condicoes observaveis de seguranca.
"""
