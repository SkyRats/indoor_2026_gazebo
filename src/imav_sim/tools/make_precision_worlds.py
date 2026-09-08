#!/usr/bin/env python3
"""Escreve os mundos de bancada de alta precisao em imav_sim/worlds/.

Os mundos sao poucos elementos repetidos com geometria diferente; escrever os
seis a mao garantiria que um dia a fisica de um deles diverge da dos outros e o
resultado deixaria de ser comparavel. O arquivo gerado e que e versionado — este
script existe para regerar todos de uma vez quando a base mudar.

Uso: python3 src/imav_sim/tools/make_precision_worlds.py
"""
from pathlib import Path

WORLDS = Path(__file__).resolve().parents[1] / 'worlds'

#: Envelope do drone com helices, em metros. Vem de vehicle.envelope_width no
#: perfil; repetido aqui so para o comentario de folga de cada mundo.
ENVELOPE = 0.333
MARGIN = 0.05

HEADER = """<?xml version="1.0" ?>
<!--
  GERADO por src/imav_sim/tools/make_precision_worlds.py — nao editar a mao.

  {description}
-->
<sdf version="1.6">
  <world name="default">

    <!-- Pose real de todos os modelos em /model_states: e como se compara a
         odometria visual com a verdade da simulacao sem chamar `gz model -p`
         por subprocesso, que estoura timeout quando o Gazebo esta ocupado. -->
    <plugin name="gazebo_ros_state" filename="libgazebo_ros_state.so">
      <ros><namespace>/</namespace></ros>
      <update_rate>30.0</update_rate>
    </plugin>

    <!-- Fisica identica em todos os mundos de bancada: o que muda entre eles e
         a geometria, e so. iters 100 segura o contato das helices finas. -->
    <physics type="ode">
      <ode>
        <solver><type>quick</type><iters>100</iters><sor>1.0</sor></solver>
        <constraints>
          <cfm>0.0</cfm><erp>0.2</erp>
          <contact_max_correcting_vel>0.1</contact_max_correcting_vel>
          <contact_surface_layer>0.0</contact_surface_layer>
        </constraints>
      </ode>
      <real_time_update_rate>-1</real_time_update_rate>
    </physics>
    <gravity>0 0 -9.8</gravity>

    <scene>
      <ambient>0.6 0.6 0.62 1</ambient>
      <background>0.8 0.83 0.86 1</background>
      <shadows>false</shadows>
    </scene>
    <light name="sun" type="directional">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.85 0.85 0.82 1</diffuse>
      <specular>0.15 0.15 0.15 1</specular>
      <direction>-0.3 0.35 -0.9</direction>
    </light>

    <model name="ground">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>60 60</size></plane></geometry>
          <surface><friction><ode><mu>100</mu><mu2>50</mu2></ode></friction></surface>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>60 60</size></plane></geometry>
          <material><script>
            <uri>file://media/materials/scripts/gazebo.material</uri>
            <name>Gazebo/Grey</name>
          </script></material>
        </visual>
      </link>
    </model>
"""

FOOTER = """
    <!-- O drone e gerado por imav_sim.model_builder dentro do diretorio do run
         e entra na frente do GAZEBO_MODEL_PATH. Nasce na origem olhando +X. -->
    <include>
      <uri>model://iris_imav</uri>
      <name>iris_imav</name>
      <pose>0 0 0 0 0 0</pose>
    </include>

  </world>
</sdf>
"""


def box(name, pose, size, colour='Gazebo/DarkGrey'):
    x, y, z = size
    return f"""
    <model name="{name}">
      <static>true</static>
      <pose>{pose}</pose>
      <link name="link">
        <collision name="collision">
          <geometry><box><size>{x} {y} {z}</size></box></geometry>
        </collision>
        <visual name="visual">
          <geometry><box><size>{x} {y} {z}</size></box></geometry>
          <material><script>
            <uri>file://media/materials/scripts/gazebo.material</uri>
            <name>{colour}</name>
          </script></material>
        </visual>
      </link>
    </model>
"""


def post(name, x, y, diameter=0.05, height=2.5):
    """Poste cilindrico fino: o caso que a estereo perde e o LiDAR pega."""
    return f"""
    <model name="{name}">
      <static>true</static>
      <pose>{x} {y} {height / 2} 0 0 0</pose>
      <link name="link">
        <collision name="collision">
          <geometry><cylinder><radius>{diameter / 2}</radius><length>{height}</length></cylinder></geometry>
        </collision>
        <visual name="visual">
          <geometry><cylinder><radius>{diameter / 2}</radius><length>{height}</length></cylinder></geometry>
          <material><script>
            <uri>file://media/materials/scripts/gazebo.material</uri>
            <name>Gazebo/Red</name>
          </script></material>
        </visual>
      </link>
    </model>
"""


def gate(name, x, y, yaw, width, height, centre_z, wall=2.0, top=2.6, thickness=0.08):
    """Parede com um vao retangular, montada com quatro caixas.

    A parede inteira e solida menos o vao: o drone tem que passar PELO vao, e
    nao contornar a parede, senao o cenario nao testa nada.
    """
    half = width / 2
    left = (wall - half) / 2
    below = centre_z - height / 2
    above = top - (centre_z + height / 2)
    parts = [
        # Batentes laterais, em coordenadas locais do vao (deslocadas por yaw).
        (f'{name}_left', (0.0, half + left / 2, top / 2), (thickness, left, top)),
        (f'{name}_right', (0.0, -(half + left / 2), top / 2), (thickness, left, top)),
        (f'{name}_sill', (0.0, 0.0, below / 2), (thickness, width, below)),
        (f'{name}_lintel', (0.0, 0.0, centre_z + height / 2 + above / 2), (thickness, width, above)),
    ]
    out = ''
    import math
    for part_name, (lx, ly, lz), size in parts:
        if size[1] <= 0 or size[2] <= 0:
            continue
        gx = x + lx * math.cos(yaw) - ly * math.sin(yaw)
        gy = y + lx * math.sin(yaw) + ly * math.cos(yaw)
        out += box(part_name, f'{gx:.4f} {gy:.4f} {lz:.4f} 0 0 {yaw:.4f}', size)
    return out


def clearance(opening):
    return opening - ENVELOPE - 2 * MARGIN


def write(name, description, body):
    text = HEADER.format(description=description) + body + FOOTER
    (WORLDS / name).write_text(text)
    print(f'{name}: {len(text.splitlines())} linhas')


def main():
    posts = ''.join([
        post('post_a', 2.0, 0.0),
        post('post_b', 3.5, 0.35),
        post('post_c', 3.5, -0.35),
        post('post_d', 5.0, 0.15),
    ])
    write('thin_posts.world',
          'Postes cilindricos de 50 mm. A 3 m o passo entre raios do LiDAR de\n'
          '  0.25 grau e 13 mm, menor que o poste — o eco existe. A estereo\n'
          '  perde o poste por falta de textura, e esse e o ponto do cenario.',
          posts)

    write('gate_600.world',
          f'Abertura de 600 x 500 mm a 1.2 m. Folga horizontal = 0.600 -\n'
          f'  {ENVELOPE:.3f} - 2*{MARGIN} = {clearance(0.60):.3f} m. Passagem viavel.',
          gate('gate', 3.0, 0.0, 0.0, 0.60, 0.50, 1.2))

    write('gate_400.world',
          f'Abertura de 400 x 400 mm a 1.2 m. Folga horizontal = 0.400 -\n'
          f'  {ENVELOPE:.3f} - 2*{MARGIN} = {clearance(0.40):.3f} m, NEGATIVA: o\n'
          '  centro do drone cabe e o drone nao. O cenario existe para checar\n'
          '  que o sistema RECUSA a passagem, nao para atravessar.',
          gate('gate', 3.0, 0.0, 0.0, 0.40, 0.40, 1.2))

    write('misaligned.world',
          'Abertura de 600 x 500 mm girada 25 graus em relacao a aproximacao.\n'
          '  A projecao vista de frente encolhe para 0.60*cos(25) = 0.544 m, e\n'
          '  a folga cai para 0.111 m: exige alinhar antes de entrar.',
          gate('gate', 3.0, 0.0, 0.4363, 0.60, 0.50, 1.2))

    write('braking.world',
          'Parede cega a 6 m da origem. A 0.35 m/s com latencia 0.2 s e\n'
          '  desaceleracao 0.5 m/s^2 a distancia de parada e\n'
          '  0.35*0.2 + 0.35^2/(2*0.5) + 0.1 = 0.293 m; somado ao raio de 0.23 m\n'
          '  o veto tem de disparar a 0.52 m da parede.',
          box('wall', '6.0 0 1.25 0 0 0', (0.2, 6.0, 2.5)))

    write('precision.world',
          'Mundo de referencia da bancada: postes finos, uma abertura de\n'
          '  600 x 500 mm e uma parede de fundo, na mesma pista. E o mundo\n'
          '  padrao dos perfis sim_smoke e sim_precision.',
          post('post_a', 2.0, 0.4) + post('post_b', 2.0, -0.4)
          + gate('gate', 4.5, 0.0, 0.0, 0.60, 0.50, 1.2)
          + box('back_wall', '8.0 0 1.3 0 0 0', (0.2, 6.0, 2.6)))


if __name__ == '__main__':
    main()
