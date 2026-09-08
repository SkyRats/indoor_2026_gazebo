# Navegação ponto a ponto

O nó `point_to_point_nav` leva o drone da pose atual até `(goal_x, goal_y)`,
mantendo uma altitude fixa. Ele usa o mapa 2D publicado pelo RTAB-Map em
`/map`, infla os obstáculos pelo raio do drone mais uma margem de segurança,
planeja com A* e envia velocidades ENU para `/ap/cmd_vel`.

A inflação usa NumPy/OpenCV, e mapas repetidos são descartados por checksum.
O A* é executado ao iniciar, quando não existe uma rota ou quando uma mudança
real do mapa bloqueia o caminho atual; ele não roda continuamente.

## Como executar

Depois de iniciar Gazebo, SITL, Micro XRCE-DDS, RTAB-Map e
`vision_pose_bridge`, compile e carregue o workspace:

```bash
colcon build --packages-select ardupilot_msgs indoor_mission --symlink-install
source install/setup.bash
```

Confirme que os dados necessários existem:

```bash
ros2 topic echo /map --once
ros2 topic echo /ap/pose/filtered --once
```

Inicie, por exemplo, um voo até `(4.0, -1.5)` a 1,5 m:

```bash
ros2 launch indoor_mission point_to_point_nav.launch.py \
  goal_x:=4.0 goal_y:=-1.5 flight_altitude:=1.5
```

Por segurança, o nó só envia movimento quando o ArduPilot está armado em
`GUIDED`. O caminho planejado fica disponível em `/point_to_point/path` e
pode ser exibido no RViz como `Path`.

Os parâmetros `robot_radius` e `safety_margin` controlam a distância aos
obstáculos. Os valores padrão são 0,45 m e 0,20 m. Células desconhecidas são
tratadas como ocupadas; portanto, o destino precisa estar na área já mapeada.

> Este planejador é 2D: ele contorna obstáculos em XY e mantém Z constante.
> Isso é apropriado para o corredor indoor e obstáculos estáticos. Para voar
> por cima/baixo de obstáculos ou reagir a objetos móveis, será necessário um
> mapa 3D e um planejador local baseado na nuvem estéreo.
