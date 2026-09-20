"""Composicao da simulacao; filhos diretos, sem launcher externo do SITL."""
import os
import json
import random
import uuid
import socket
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess,
                            IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from imav_bringup import profiles
from imav_sim import arena_builder, model_builder

#: hotbox_seed=0 pede uma semente nova a cada execucao; o sorteio em si nao e
#: algoritmo de arena (nao decide geometria, so qual inteiro vira a entrada
#: do RNG de imav_sim.arena_builder.sample_hotboxes), entao mora aqui como o
#: uuid do run_dir default, e nao em imav_sim.
_SEED_MAX = 2**31 - 1

#: Argumentos que podem sobrescrever o perfil. Nao existe nenhum argumento de
#: algoritmo: se um valor precisa variar, ele vira chave de perfil.
OVERRIDES = {
    'gui': ('launch', 'gui', lambda v: v.lower() == 'true'),
    'world': ('launch', 'world', str),
    'localization_mode': ('launch', 'localization_mode', str),
    'mission': ('launch', 'mission', str),
    'use_sim_time': ('launch', 'use_sim_time', lambda v: v.lower() == 'true'),
}


def _required_dir(name):
    value = os.environ.get(name)
    if not value or not Path(value).is_dir():
        raise RuntimeError(
            f'{name} nao aponta para um diretorio existente ({value!r}). '
            'Defina em config/local.env — ver docs/setup.md.')
    return Path(value)


def _gazebo_env(profile, model_dir):
    """GAZEBO_* desta execucao, sem tocar no ambiente de outra sessao."""
    sim_share = Path(get_package_share_directory('imav_sim'))
    plugins_lib = Path(get_package_share_directory('imav_gazebo_plugins')).parents[1] / 'lib'
    ardupilot_gazebo = _required_dir('ARDUPILOT_GAZEBO_DIR')

    def joined(name, entries):
        existing = os.environ.get(name, '')
        return os.pathsep.join([str(e) for e in entries] + ([existing] if existing else []))

    return {
        # Porta propria: uma sessao manual em 11345 continua de pe e intacta.
        'GAZEBO_MASTER_URI': f'http://127.0.0.1:{profile["launch"]["gazebo_port"]}',
        # O modelo gerado vem primeiro e sombreia qualquer copia antiga.
        'GAZEBO_MODEL_PATH': joined('GAZEBO_MODEL_PATH', [
            model_dir, sim_share / 'models', ardupilot_gazebo / 'models',
            '/usr/share/gazebo-11/models']),
        'GAZEBO_PLUGIN_PATH': joined('GAZEBO_PLUGIN_PATH', [
            ardupilot_gazebo / 'build', plugins_lib,
            Path('/opt/ros') / os.environ.get('ROS_DISTRO', 'humble') / 'lib',
            '/usr/lib/x86_64-linux-gnu/gazebo-11/plugins']),
        'GAZEBO_RESOURCE_PATH': joined('GAZEBO_RESOURCE_PATH', [
            sim_share, '/usr/share/gazebo-11']),
    }


def _sitl_parameters(profile, run_dir, config_dir):
    """Junta o arquivo de parametros do EKF com o que a execucao decide.

    Fica no diretorio do run: o que o SITL carregou vira evidencia do teste,
    em vez de depender de qual copia do .parm estava no disco naquele dia.
    """
    base = Path(config_dir) / 'ardupilot' / 'ek3_external_nav.parm'
    text = base.read_text()
    if profile['launch']['localization_provider'] == 'sitl_gps':
        text += '\n' + (Path(config_dir)/'ardupilot'/'sitl_gps_test.parm').read_text()
    text += (
        '\n# ---- acrescentado por sim.launch.py a partir do perfil ----\n'
        'DDS_ENABLE        1\n'
        f'DDS_UDP_PORT      {profile["launch"]["dds_port"]}\n'
        f'DDS_DOMAIN_ID     {os.environ.get("ROS_DOMAIN_ID", "0")}\n')
    path = Path(run_dir) / 'sitl.parm'
    path.write_text(text)
    return path


def _setup(context, *args, **kwargs):
    share = Path(get_package_share_directory('imav_bringup'))
    config_dir = share / 'config'
    run_dir = Path(LaunchConfiguration('run_dir').perform(context))
    run_dir.mkdir(parents=True, exist_ok=True)
    if (run_dir / 'profile_resolved.yaml').exists():
        raise RuntimeError('run_dir ja utilizado; escolha um diretorio novo')

    profile_name = LaunchConfiguration('profile').perform(context)
    profile = profiles.load(profile_name, config_dir)
    applied = {}
    for argument, (section, key, cast) in OVERRIDES.items():
        raw = LaunchConfiguration(argument).perform(context)
        if raw:
            profile[section][key] = cast(raw)
            applied[f'{section}.{key}'] = profile[section][key]
    errors = profiles.validate(profile, profiles.load_schema(config_dir))
    if errors:
        raise RuntimeError('sobrescrita invalida:\n  ' + '\n  '.join(errors))
    if profile['target'] != 'sim':
        raise RuntimeError(f'{profile_name} tem target={profile["target"]}; '
                           'sim.launch.py so compoe simulacao')

    schema = profiles.load_schema(config_dir)
    for section, spec in schema.items():
        if section in profile and spec.get('_kind') == 'ros':
            profile[section] = profiles.ros_parameters(profile,schema,section)
    profile_file = run_dir / 'profile_resolved.yaml'
    profile_file.write_text(yaml.safe_dump(profile, sort_keys=True, allow_unicode=True))
    (run_dir / 'overrides.json').write_text(json.dumps(applied, sort_keys=True))

    settings = profile['launch']
    model_dir = model_builder.build(profile, run_dir / 'models')
    imav_sim_share = Path(get_package_share_directory('imav_sim'))
    arena_config = arena_builder.load_config(imav_sim_share / 'config' / 'imav2026_arena.yaml')
    seed = profile['sim_arena']['hotbox_seed'] or random.SystemRandom().randint(1, _SEED_MAX)
    arena_model_dir = arena_builder.build(arena_config, run_dir / 'models', seed)
    arena_builder.build_landing_platform(
        run_dir / 'models', profile['sim_arena']['landing_platform_mode'])
    environment = _gazebo_env(profile, model_dir.parent)
    world = imav_sim_share / 'worlds' / settings['world']
    if not world.is_file():
        raise RuntimeError(f'mundo inexistente: {world}')

    timeout = str(settings['timeout'])
    use_sim_time = bool(settings['use_sim_time'])
    faults = model_builder.faults_active(profile['fault_injection'])

    gazebo_parameters = run_dir / 'gazebo.yaml'
    gazebo_parameters.write_text(yaml.safe_dump({'gazebo':{'ros__parameters':{'publish_rate':settings['clock_hz']}}}))
    gazebo_cmd = ['gzserver', '--verbose', '-s', 'libgazebo_ros_init.so',
                  '-s', 'libgazebo_ros_factory.so', str(world),
                  '--ros-args', '--params-file', str(gazebo_parameters), '--']
    # Headless aqui significa sem gzclient. Se existe um DISPLAY utilizavel,
    # o gzserver ainda deve usa-lo para renderizar os sensores na GPU. Forcar
    # llvmpipe derrubou tres cameras de 30 Hz para cerca de 4,7 Hz nesta RTX.
    # Xvfb/software fica como fallback somente para hosts realmente sem X.
    if not settings['gui'] and not os.environ.get('DISPLAY'):
        gazebo_cmd = ['xvfb-run', '-a', '-s', '-screen 0 1280x720x24'] + gazebo_cmd
        environment['LIBGL_ALWAYS_SOFTWARE'] = '1'
    gzserver = ExecuteProcess(
        name='gzserver', output='both', additional_env=environment,
        cmd=gazebo_cmd)
    processes = [gzserver]
    if settings['gui']:
        processes.append(ExecuteProcess(
            name='gzclient', output='both', additional_env=environment,
            cmd=['gzclient', '--verbose']))

    agent = ExecuteProcess(
        name='micro_xrce_agent', output='both',
        cmd=[os.environ.get('MICROXRCEAGENT_BIN', 'MicroXRCEAgent'),
             'udp4', '-p', str(settings['dds_port'])])
    processes.append(agent)

    # Portao 1: o SITL so entra depois que o Gazebo esta publicando /clock.
    # Antes disso o plugin ArduPilot nao responde e o SITL desiste sozinho.
    wait_gazebo = Node(
        package='imav_bringup', executable='wait_for', name='wait_gazebo',
        output='both', parameters=[{'use_sim_time': False}],
        arguments=['--topics', '/clock', '--timeout', timeout, '--label', 'gazebo'])

    ardupilot = _required_dir('ARDUPILOT_DIR')
    sitl_dir = run_dir / 'sitl'
    sitl_dir.mkdir(exist_ok=True)
    parameters = _sitl_parameters(profile, run_dir, config_dir)
    sitl = ExecuteProcess(
        name='ardupilot_sitl', output='both', cwd=str(sitl_dir),
        cmd=[str(ardupilot / 'build/sitl/bin/arducopter'),
             '--model', 'gazebo-iris', '--speedup', str(settings['speedup']),
             '--instance', str(settings['instance']), '--defaults', str(parameters),
             '--serial0', f'udpclient:127.0.0.1:{5760 + 10*settings["instance"]}',
             '--use_sim_time', 'true'])

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(Path(get_package_share_directory(
            'imav_localization')) / 'launch' / 'localization.launch.py')),
        launch_arguments={'profile_file': str(profile_file)}.items())

    # Com falhas o injetor e o dono de /scan e o depth_scan publica o cru,
    # como os sensores do modelo fazem com /range/down.
    autonomy = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(Path(get_package_share_directory(
            'imav_autonomy')) / 'launch' / 'autonomy.launch.py')),
        launch_arguments={'profile_file': str(profile_file),
                          'scan_topic': '/sim/raw/scan' if faults else '/scan'}.items())

    thermal_camera = Node(
        package='imav_sim', executable='thermal_camera_sim', name='thermal_camera_sim',
        output='both', parameters=[
            {'use_sim_time': use_sim_time,
             'arena_model_path': str(arena_model_dir / 'model.sdf')},
            profile['thermal_camera_sim']])
    dark_room_camera = Node(
        package='imav_sim', executable='dark_room_camera_sim', name='dark_room_camera_sim',
        output='both', parameters=[
            {'use_sim_time': use_sim_time,
             'arena_model_path': str(arena_model_dir / 'model.sdf')},
            profile['dark_room_camera_sim']])
    after_clock = [sitl, localization, autonomy]
    if settings['thermal_detection']:
        after_clock.append(thermal_camera)
    if settings['room_inspect']:
        after_clock.append(dark_room_camera)
    if faults:
        after_clock.append(Node(
            package='imav_sim', executable='fault_injection', name='fault_injection',
            output='both',
            parameters=[{'use_sim_time': use_sim_time}, profile['fault_injection']]))

    # Portao 2: confirma que a sessao DDS subiu. So observa; nada depende dele
    # para iniciar, mas a falha derruba a pilha em vez de deixar meia de pe.
    wait_ap = Node(
        package='imav_bringup', executable='wait_for', name='wait_ardupilot',
        output='both', parameters=[{'use_sim_time': False}],
        arguments=['--topics', '/ap/status', '--timeout', timeout, '--label', 'ardupilot'])

    def _gate(target, on_success):
        """Segue em frente se o portao passou; derruba tudo se nao passou."""
        return RegisterEventHandler(OnProcessExit(
            target_action=target,
            on_exit=lambda event, ctx: (
                list(on_success) if event.returncode == 0
                else [EmitEvent(event=Shutdown(reason=f'{target.name} falhou'))])))

    def on_exit(event, ctx):
        # Included launches remain owners of their nodes; this handler observes all exits.
        if ctx.is_shutdown or event.action in (wait_gazebo, wait_ap):
            return []
        if getattr(event.action, 'node_executable', None) == 'smoke_check':
            return []
        label = str(event.action.name)
        if 'smoke_check' in label:
            return []
        report = {'state': 'EMERGENCY', 'component': label, 'returncode': event.returncode}
        (run_dir / 'critical_failure.json').write_text(json.dumps(report))
        return [EmitEvent(event=Shutdown(reason='EMERGENCY: processo critico terminou: '+label))]

    return ([RegisterEventHandler(OnProcessExit(on_exit=on_exit)),
             _gate(wait_gazebo, after_clock + [wait_ap]), _gate(wait_ap, [])]
            + processes + [wait_gazebo])


def generate_launch_description():
    default_run = Path(os.environ.get('IMAV_RUN_DIR', Path.cwd() / 'artifacts' / 'runs' / ('manual-'+uuid.uuid4().hex[:12])))
    return LaunchDescription([
        DeclareLaunchArgument('profile', default_value='sim_cuvslam',
                              description='perfil versionado em imav_bringup/config/profiles'),
        DeclareLaunchArgument('run_dir', default_value=str(default_run),
                              description='onde ficam perfil resolvido, modelo gerado e logs'),
        DeclareLaunchArgument('gui', default_value='',
                              description='sobrescreve launch.gui do perfil (true/false)'),
        DeclareLaunchArgument('world', default_value='',
                              description='sobrescreve launch.world do perfil'),
        DeclareLaunchArgument('localization_mode', default_value='',
                              description='sobrescreve launch.localization_mode do perfil'),
        DeclareLaunchArgument('mission', default_value='',
                              description='sobrescreve launch.mission do perfil'),
        DeclareLaunchArgument('use_sim_time', default_value='',
                              description='sobrescreve launch.use_sim_time do perfil'),
        OpaqueFunction(function=_setup),
    ])
