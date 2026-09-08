# ADR 0005 — Simulação e hardware compartilham os contratos ROS

**Status:** aceito · **Contexto:** fundação IMAV 2026

## Problema

Código que só funciona no simulador não prova nada sobre o drone. Se a
autonomia souber em qual dos dois está, a diferença vira condicional espalhada
pelo código, e o que se testa deixa de ser o que voa.

## Decisão

O que muda entre simulação e hardware é **de onde vêm os dados**, nunca o
contrato. `/scan`, `/range/down`, `/localization/odom`, `/ap/tf`,
`/ap/cmd_vel`, `/autonomy/*` e a árvore de TF são idênticos nos dois lados.

- `imav_sim` existe só na simulação e **não é dependência da autonomia**.
- O perfil declara `target: sim` ou `target: hardware`; o validador recusa
  seção de simulação num perfil de hardware.
- Nenhum nó da autonomia importa `imav_sim` — testado.

## Sobre profundidade

A ZED Mini simulada é um **par estéreo de verdade**, não um
`<sensor type="depth">`. Um sensor de profundidade tira o valor do z-buffer:
exato até o clip, indiferente à textura da cena, otimista demais frente ao
sensor real. O backend selecionado recebe duas imagens retificadas e CameraInfo
com baseline realista; profundidade perfeita não substitui estéreo.

## Consequências

- `hardware.launch.py` compõe localização e autonomia. Drivers de LiDAR e
  rangefinder continuam dependências do hardware e precisam ser definidos na
  bancada.
- A injeção de falhas serve para aproximar a simulação do hardware, não para
  substituir voo.
- Nada aqui foi validado no drone real. Simulação passar não é hardware
  funcionar.
