#!/usr/bin/env python3
"""CLI do projeto IMAV 2026. Chame por ./tools/imav, nunca direto.

Cada execucao de `sim` ou `test` cria artifacts/runs/<id>/ com o perfil
resolvido, os parametros do SITL, os commits das dependencias, os logs por
componente e o relatorio final — para que "com quais parametros e versoes esse
teste passou" tenha resposta depois.

Encerramento: cada execucao roda no proprio grupo de processos e so os membros
desse grupo sao sinalizados. Nao ha `pkill` em lugar nenhum deste arquivo, de
proposito: pkill -f gzserver derrubaria a sessao de outra pessoa na mesma
maquina.
"""
import argparse
import selectors
import uuid
import hashlib
import errno
import json
import os
import re
import shutil
import signal
import socket
import shlex
import subprocess
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

import yaml

ROOT = Path(os.environ.get('IMAV_ROOT', Path(__file__).resolve().parents[1]))
RUNS = ROOT / 'artifacts' / 'runs'
CONFIG = ROOT / 'src' / 'imav_bringup' / 'config'
GREEN, RED, YELLOW, RESET = '\033[32m', '\033[31m', '\033[33m', '\033[0m'


def say(mark, colour, message):
    print(f'{colour}{mark}{RESET} {message}')


def run_text(cmd, timeout=20, **kwargs):
    """Saida de um comando, ou None se ele nao existe ou falhou."""
    try:
        out = subprocess.run(
            cmd, capture_output=True, text=True, timeout=timeout, **kwargs)
    except (OSError, subprocess.SubprocessError):
        return None
    return (out.stdout or out.stderr).strip() or None if out.returncode == 0 else None


def git_head(path):
    return run_text(['git', '-C', str(path), 'rev-parse', 'HEAD'])


#: L4T -> JetPack. So as faixas confirmadas; versao fora delas devolve None em
#: vez de um palpite, porque o doctor decide compatibilidade com este valor.
JETPACK_BY_L4T = (
    ('36.4', '6.2'),
    ('36.3', '6.0'),
    ('35.4', '5.1.2'),
    ('35.3', '5.1.1'),
)


def detect_l4t(release=Path('/etc/nv_tegra_release')):
    """Versao do L4T e a fonte de onde ela veio.

    O pacote apt `nvidia-l4t-core` nao existe em toda imagem: placa de
    terceiros (a leetop 603 desta Orin Nano, por exemplo) e flashada com BSP
    proprio e nao registra os pacotes NVIDIA. O /etc/nv_tegra_release existe em
    todas, e e onde o proprio L4T se identifica:

        # R36 (release), REVISION: 4.7, GCID: ...
    """
    package = run_text(['dpkg-query', '-W', '-f=${Version}', 'nvidia-l4t-core'])
    if package:
        return package, 'dpkg:nvidia-l4t-core'
    if release.is_file():
        match = re.search(r'R(\d+).*?REVISION:\s*([\d.]+)', release.read_text())
        if match:
            return f'{match.group(1)}.{match.group(2)}', str(release)
    return None, None


def jetpack_from_l4t(l4t):
    for prefix, jetpack in JETPACK_BY_L4T:
        if l4t.startswith(prefix):
            return jetpack
    return None


def detect_zed_sdk(version_file=Path('/usr/local/zed/zed-config-version.cmake')):
    """Versao do ZED SDK, preferindo o arquivo a invocar o binario.

    ZED_Explorer e ferramenta grafica: chama-la so para ler a versao pode
    travar sem DISPLAY. O zed-config-version.cmake vem junto com o SDK e
    responde na hora.
    """
    if version_file.is_file():
        match = re.search(r'PACKAGE_VERSION\s+"([^"]+)"', version_file.read_text())
        if match:
            return match.group(1), str(version_file)
    package = run_text(['dpkg-query', '-W', '-f=${Version}', 'zed'])
    if package:
        return package, 'dpkg:zed'
    return None, None


def hardware_inventory():
    """Facts available locally; missing values remain explicit nulls."""
    model_path = Path('/proc/device-tree/model')
    model = model_path.read_bytes().rstrip(b'\0').decode(errors='replace') \
        if model_path.is_file() else None
    memory_kib = None
    try:
        memory_kib = int(next(line.split()[1] for line in Path('/proc/meminfo').read_text().splitlines()
                              if line.startswith('MemTotal:')))
    except (OSError, StopIteration, ValueError):
        pass
    l4t, l4t_source = detect_l4t()
    jetpack = run_text(['dpkg-query', '-W', '-f=${Version}', 'nvidia-jetpack'])
    jetpack_source = 'dpkg:nvidia-jetpack' if jetpack else None
    if not jetpack and l4t:
        jetpack = jetpack_from_l4t(l4t)
        jetpack_source = f'inferido de L4T {l4t}' if jetpack else None
    zed_sdk, zed_source = detect_zed_sdk()
    zed_wrapper = run_text(['ros2', 'pkg', 'prefix', 'zed_wrapper'])
    return {'model': model, 'memory_gib': round(memory_kib/1024/1024, 2) if memory_kib else None,
            'jetpack': jetpack, 'jetpack_source': jetpack_source,
            'l4t': l4t, 'l4t_source': l4t_source,
            'zed_sdk': zed_sdk, 'zed_sdk_source': zed_source,
            'zed_ros2_wrapper': zed_wrapper, 'architecture': os.uname().machine}


def provider_available(provider):
    packages = {
        # cuVSLAM receives mono8 images through two accelerated converters in
        # cuvslam.launch.py; both packages are required for a usable backend.
        'cuvslam': ('isaac_ros_visual_slam', 'isaac_ros_image_proc'),
        'zed_sdk': ('zed_wrapper',),
        'rtabmap_legacy': ('rtabmap_odom',),
        # A referencia GPS do SITL vive neste repositorio (ADR 0013): nada
        # externo a instalar, e o doctor nao pode cair num KeyError por isso.
        'sitl_gps': (),
    }[provider]
    return all(run_text(['ros2', 'pkg', 'prefix', package]) is not None
               for package in packages)


def port_free(port, udp=False):
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM if udp else socket.SOCK_STREAM) as probe:
        probe.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            probe.bind(('127.0.0.1', int(port)))
        except OSError:
            return False
    return True


def load_profiles_module():
    sys.path.insert(0, str(ROOT / 'src' / 'imav_bringup'))
    from imav_bringup import profiles
    return profiles


# --------------------------------------------------------------------------
# runs


def new_run(profile_name, kind):
    stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S.%fZ')
    run_dir = RUNS / f'{stamp}-{kind}-{profile_name}'
    (run_dir / 'logs').mkdir(parents=True, exist_ok=True)
    link = RUNS / 'latest'
    if link.is_symlink() or link.exists():
        link.unlink()
    link.symlink_to(run_dir.name)
    return run_dir


def metadata(run_dir, profile_name, kind, command):
    deps = {}
    for name, variable in (('ardupilot', 'ARDUPILOT_DIR'),
                           ('ardupilot_gazebo', 'ARDUPILOT_GAZEBO_DIR'),
                           ('micro_xrce_dds_gen', 'MICROXRCEDDSGEN_DIR')):
        path = os.environ.get(variable)
        deps[name] = {'path': path, 'commit': git_head(path) if path else None}
    gazebo = run_text(['gzserver', '--version'])
    try:
        selected_provider = load_profiles_module().load(
            profile_name, CONFIG)['launch']['localization_provider']
    except Exception:  # metadata must still exist when a profile is broken
        selected_provider = None
    data = {
        'run_id': run_dir.name,
        'kind': kind,
        'profile': profile_name,
        'localization_provider': selected_provider,
        'command': command,
        'started_utc': datetime.now(timezone.utc).isoformat(),
        'git': {
            'commit': git_head(ROOT),
            'branch': run_text(['git', '-C', str(ROOT), 'rev-parse', '--abbrev-ref', 'HEAD']),
            'dirty': bool(run_text(['git', '-C', str(ROOT), 'status', '--porcelain'])),
        },
        'dependencies': deps,
        'binaries': {
            'gazebo': gazebo.splitlines()[0] if gazebo else None,
            'ros_distro': os.environ.get('ROS_DISTRO'),
            'micro_xrce_agent': os.environ.get('MICROXRCEAGENT_BIN'),
            'agent_version': run_text([os.environ.get('MICROXRCEAGENT_BIN', 'MicroXRCEAgent'), '--version']),
            'rtabmap': run_text(['dpkg-query', '-W', 'ros-humble-rtabmap-odom']),
            'isaac_ros_visual_slam': run_text(
                ['ros2', 'pkg', 'prefix', 'isaac_ros_visual_slam']),
            'zed_ros2_wrapper': run_text(['ros2', 'pkg', 'prefix', 'zed_wrapper']),
            'python': sys.version.split()[0],
        },
        'ros_domain_id': os.environ.get('ROS_DOMAIN_ID'),
        'environment': {k: os.environ.get(k) for k in (
            'ARDUPILOT_DIR', 'ARDUPILOT_GAZEBO_DIR', 'MICROXRCEDDSGEN_DIR',
            'MICROXRCEAGENT_BIN', 'DISPLAY')},
        'hardware': hardware_inventory(),
    }
    data['binary_sha256'] = {}
    for name, path in [('agent', os.environ.get('MICROXRCEAGENT_BIN', '')),
                       ('sitl', str(Path(os.environ.get('ARDUPILOT_DIR',''))/'build/sitl/bin/arducopter'))]:
        if Path(path).is_file():
            data['binary_sha256'][name] = hashlib.sha256(Path(path).read_bytes()).hexdigest()
    (run_dir / 'metadata.json').write_text(json.dumps(data, indent=2, sort_keys=True))
    return data


def resolve_run(name):
    if name:
        candidate = RUNS / name
        if not candidate.is_dir():
            raise SystemExit(f'run inexistente: {candidate}')
        return candidate
    latest = RUNS / 'latest'
    if not latest.exists():
        raise SystemExit('nenhuma execucao registrada em artifacts/runs/')
    return latest.resolve()


def group_alive(pgid):
    """Verdadeiro se ainda existe algum processo no grupo."""
    try:
        os.killpg(pgid, 0)
    except OSError as error:
        return error.errno != errno.ESRCH
    return True


def group_members(pgid):
    out = run_text(['ps', '-eo', 'pid,pgid,cmd', '--no-headers'])
    if not out:
        return []
    members = []
    for line in out.splitlines():
        parts = line.split(None, 2)
        if len(parts) == 3 and parts[1].isdigit() and int(parts[1]) == pgid:
            members.append((int(parts[0]), parts[2]))
    return members


def owned_processes(token):
    """Find only processes inheriting this run's unguessable token."""
    if not token:
        return []
    result = []
    marker = ('IMAV_RUN_TOKEN='+token).encode()
    for path in Path('/proc').glob('[0-9]*'):
        try:
            if marker in (path/'environ').read_bytes().split(b'\0'):
                state = (path/'stat').read_text().split(') ',1)[1].split()[0]
                if state != 'Z':
                    result.append(int(path.name))
        except (OSError, ValueError):
            continue
    return result


def orphan_token(environ, root):
    """Token de execucao deste repo carregado por um processo, ou None.

    Filtra por IMAV_ROOT: a sessao de outra pessoa tem outro root, entao esta
    varredura nunca a alcanca. Nao ha busca por nome de processo.
    """
    if ('IMAV_ROOT='+str(root)).encode() not in environ:
        return None
    for entry in environ:
        if entry.startswith(b'IMAV_RUN_TOKEN='):
            return entry.split(b'=', 1)[1].decode() or None
    return None


def orphan_tokens(known):
    """Execucoes vivas deste repo que nenhum run.json registra mais.

    Apagar o diretorio de um run com a pilha no ar tornava aquela pilha
    inalcancavel pelo `down`, que trabalha a partir do run.json de dentro
    dele. Duas pilhas no mesmo dominio duplicam todo no, o supervisor fica em
    HOLD e o ensaio seguinte morre esperando saude — sem nada apontar a causa.
    """
    found = set()
    for path in Path('/proc').glob('[0-9]*'):
        try:
            if (path/'stat').read_text().split(') ', 1)[1].split()[0] == 'Z':
                continue
            token = orphan_token((path/'environ').read_bytes().split(b'\0'), ROOT)
        except (OSError, ValueError, IndexError):
            continue
        if token and token not in known:
            found.add(token)
    return sorted(found)


def registered_tokens():
    tokens = set()
    if not RUNS.is_dir():
        return tokens
    for directory in RUNS.iterdir():
        state_file = directory / 'run.json'
        try:
            tokens.add(json.loads(state_file.read_text()).get('token'))
        except (OSError, ValueError):
            continue
    return tokens


def signal_owned(token, number, only=None):
    for pid in owned_processes(token):
        if only is not None and pid != only:
            continue
        try:
            # pidfd pins identity, so PID reuse cannot signal another process.
            fd = os.pidfd_open(pid)
            try:
                if pid in owned_processes(token):
                    signal.pidfd_send_signal(fd, number)
            finally:
                os.close(fd)
        except ProcessLookupError:
            pass


def stop_owned(token, leader=None, poll=lambda: None):
    for number, patience in ((signal.SIGINT, 12), (signal.SIGTERM, 4), (signal.SIGKILL, 2)):
        signal_owned(token, number, only=leader if number == signal.SIGINT else None)
        end = time.monotonic()+patience
        while time.monotonic() < end:
            poll()
            if not owned_processes(token):
                return True
            time.sleep(0.05)
    return not owned_processes(token)


def launch(run_dir, arguments, timeout):
    environment = dict(os.environ)
    token = uuid.uuid4().hex
    environment.update(ROS_LOG_DIR=str(run_dir/'logs'), IMAV_RUN_DIR=str(run_dir), IMAV_RUN_TOKEN=token)
    command = ['ros2', 'launch'] + arguments
    (run_dir/'launch_command.txt').write_text(' '.join(command)+'\n')
    process = subprocess.Popen(command, env=environment, cwd=str(ROOT),
                               stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                               start_new_session=True)
    pgid = os.getpgid(process.pid)
    state = {'pgid':pgid, 'pid':process.pid, 'token':token, 'started':time.time()}
    (run_dir/'run.json').write_text(json.dumps(state,indent=2))
    interrupted = False
    timed_out = False

    def on_signal(signum, frame):
        nonlocal interrupted
        interrupted = True

    previous = {sig:signal.signal(sig,on_signal) for sig in (signal.SIGINT,signal.SIGTERM)}
    deadline = time.monotonic()+timeout
    selector = selectors.DefaultSelector()
    selector.register(process.stdout,selectors.EVENT_READ)
    clean = False
    try:
        with (run_dir/'logs/console.log').open('wb') as log:
            while process.poll() is None:
                if interrupted or time.monotonic() >= deadline:
                    timed_out = not interrupted
                    break
                for key,_ in selector.select(timeout=0.2):
                    chunk = os.read(key.fileobj.fileno(),65536)
                    if chunk:
                        log.write(chunk); log.flush()
                        sys.stdout.write(chunk.decode(errors='replace')); sys.stdout.flush()
                    else:
                        selector.unregister(key.fileobj)
            clean = stop_owned(token,process.pid,process.poll)
            process.wait(timeout=3)
            remaining = process.stdout.read()
            log.write(remaining)
            sys.stdout.write(remaining.decode(errors='replace'))
    finally:
        if not clean:
            stop_owned(token,process.pid,process.poll)
        selector.close()
        process.stdout.close()
        for sig,handler in previous.items():
            signal.signal(sig,handler)
    code = 130 if interrupted else 124 if timed_out else process.returncode
    if not clean or (run_dir/'critical_failure.json').exists():
        code = code or 70
    state.update(exit_code=code,interrupted=interrupted,timed_out=timed_out,
                 finished=time.time(),leftover_processes=owned_processes(token))
    (run_dir/'run.json').write_text(json.dumps(state,indent=2))
    return code,pgid


# --------------------------------------------------------------------------
# comandos


def interactive_environment():
    """Ambiente para inspecao manual, alem do que o wrapper ja carregou.

    O wrapper resolveu ROS, overlay e config/local.env antes de chegar aqui. O
    que falta e o GAZEBO_MASTER_URI da execucao ATIVA: sem ele, um `gz topic`
    conversa com o Gazebo errado — ou com nenhum.
    """
    extra = {}
    link = RUNS / 'latest'
    profile_file = link / 'profile_resolved.yaml'
    if profile_file.is_file():
        import yaml
        launch_cfg = yaml.safe_load(profile_file.read_text())['launch']
        extra['GAZEBO_MASTER_URI'] = f'http://127.0.0.1:{launch_cfg["gazebo_port"]}'
        extra['IMAV_RUN_DIR'] = str(link.resolve())
    return extra


def cmd_env(args):
    """Imprime o ambiente para `source <(./tools/imav env)`."""
    exported = dict(interactive_environment())
    for name in ('ROS_DISTRO', 'ROS_DOMAIN_ID', 'AMENT_PREFIX_PATH', 'PATH',
                 'PYTHONPATH', 'LD_LIBRARY_PATH', 'ARDUPILOT_DIR',
                 'ARDUPILOT_GAZEBO_DIR', 'MICROXRCEAGENT_BIN', 'IMAV_ROOT',
                 # numpy/OpenBLAS com varias threads fica em spin-wait apos
                 # cada operacao pequena (ver tools/imav); todo processo da
                 # pilha precisa herdar isto, entao entra no `env` tambem.
                 'OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS'):
        if os.environ.get(name):
            exported.setdefault(name, os.environ[name])
    for name, value in sorted(exported.items()):
        print(f'export {name}={shlex.quote(value)}')
    return 0


def cmd_shell(args):
    """Abre um bash interativo com o ambiente do projeto ja carregado."""
    environment = dict(os.environ)
    environment.update(interactive_environment())
    domain = environment.get('ROS_DOMAIN_ID', '0')
    master = environment.get('GAZEBO_MASTER_URI', '(nenhuma execucao ativa)')
    say('>', GREEN, f'ROS_DOMAIN_ID={domain}  GAZEBO_MASTER_URI={master}')
    say('>', GREEN, 'shell do projeto; `exit` para sair')
    return subprocess.call(['bash'], env=environment, cwd=str(ROOT))


def workspace_packages():
    """Mapeia nome de pacote -> caminhos, do jeito que o colcon enxerga.

    Um diretorio com COLCON_IGNORE (ou dentro de um) nao conta, porque o colcon
    tambem nao o ve. Diretorio ignorado ainda aparece no aviso do doctor.
    """
    import xml.etree.ElementTree as ET
    found = {}
    for manifest in ROOT.rglob('package.xml'):
        relative = manifest.relative_to(ROOT)
        if relative.parts[0] in ('build', 'install', 'log', '.git'):
            continue
        ignored = any((ROOT.joinpath(*relative.parts[:depth]) / 'COLCON_IGNORE').exists()
                      for depth in range(1, len(relative.parts)))
        try:
            name = ET.parse(manifest).getroot().findtext('name')
        except ET.ParseError:
            continue
        label = str(manifest.parent) + (' (ignorado)' if ignored else '')
        found.setdefault(name, []).append(str(relative.parent) + (' [COLCON_IGNORE]' if ignored else ''))
    return found


def cmd_doctor(args):
    profiles = load_profiles_module()
    problems, warnings = [], []

    def check(condition, ok_message, bad_message, fatal=True):
        if condition:
            say('v', GREEN, ok_message)
        elif fatal:
            problems.append(bad_message)
            say('x', RED, bad_message)
        else:
            warnings.append(bad_message)
            say('!', YELLOW, bad_message)

    distro = os.environ.get('ROS_DISTRO')
    check(distro and Path(f'/opt/ros/{distro}').is_dir(),
          f'ROS 2 {distro}', f'ROS_DISTRO={distro!r} sem /opt/ros correspondente')
    for binary in ('ros2', 'colcon', 'gzserver'):
        check(shutil.which(binary), f'{binary} em {shutil.which(binary)}',
              f'{binary} nao encontrado no PATH')
    agent = os.environ.get('MICROXRCEAGENT_BIN', 'MicroXRCEAgent')
    check(shutil.which(agent) or Path(agent).is_file(),
          f'MicroXRCEAgent em {agent}',
          f'MICROXRCEAGENT_BIN={agent!r} nao existe')

    # `cp config/local.env.example config/local.env` repetido apaga a
    # configuracao e aponta tudo para arvores recem-clonadas, sem build. O
    # sintoma vira "arducopter ausente", que nao sugere a causa.
    local_env = ROOT / 'config' / 'local.env'
    example = ROOT / 'config' / 'local.env.example'
    if local_env.is_file() and example.is_file():
        check(local_env.read_text() != example.read_text(),
              'config/local.env ajustado para esta maquina',
              'config/local.env e uma copia intacta do .example: a configuracao '
              'foi sobrescrita. Edite com `nano config/local.env`.', fatal=False)

    ardupilot = os.environ.get('ARDUPILOT_DIR', '')
    check(ardupilot and Path(ardupilot, 'Tools/autotest/sim_vehicle.py').is_file(),
          f'ArduPilot em {ardupilot}',
          f'ARDUPILOT_DIR={ardupilot!r} sem Tools/autotest/sim_vehicle.py')
    check(ardupilot and Path(ardupilot, 'build/sitl/bin/arducopter').is_file(),
          'binario arducopter compilado',
          'build/sitl/bin/arducopter ausente: rode ./waf configure --board sitl --enable-DDS && ./waf copter')
    gazebo_plugin = os.environ.get('ARDUPILOT_GAZEBO_DIR', '')
    check(gazebo_plugin and Path(gazebo_plugin, 'build/libArduPilotPlugin.so').is_file(),
          'libArduPilotPlugin.so compilado',
          f'ARDUPILOT_GAZEBO_DIR={gazebo_plugin!r} sem build/libArduPilotPlugin.so')
    check(Path(os.environ.get('MICROXRCEDDSGEN_DIR', '/nao-existe')).is_dir(),
          'Micro-XRCE-DDS-Gen presente',
          'MICROXRCEDDSGEN_DIR ausente (so e preciso para regerar as mensagens do AP_DDS)',
          fatal=False)

    pinned = {}
    versions = ROOT / 'dependencies' / 'versions.yaml'
    if versions.is_file():
        import yaml
        pinned = yaml.safe_load(versions.read_text()).get('repositories', {})
    for name, variable in (('ardupilot', 'ARDUPILOT_DIR'),
                           ('ardupilot_gazebo', 'ARDUPILOT_GAZEBO_DIR'),
                           ('Micro-XRCE-DDS-Gen', 'MICROXRCEDDSGEN_DIR')):
        path = os.environ.get(variable)
        expected = (pinned.get(name) or {}).get('version')
        actual = git_head(path) if path else None
        if not expected or not actual:
            continue
        check(actual == expected, f'{name} no commit fixado ({actual[:12]})',
              f'{name} em {actual[:12]}, fixado {expected[:12]} em dependencies/versions.yaml',
              fatal=False)

    # Duas arvores da mesma dependencia sao faceis de criar (o bootstrap clona
    # em IMAV_DEPS_ROOT, o local.env pode apontar para outro lugar) e caras de
    # descobrir: compila-se a errada e nada muda.
    deps_root = Path(os.environ.get('IMAV_DEPS_ROOT', Path.home() / 'imav2026_deps'))
    for name, variable in (('ardupilot', 'ARDUPILOT_DIR'),
                           ('ardupilot_gazebo', 'ARDUPILOT_GAZEBO_DIR')):
        in_use = os.environ.get(variable)
        clone = deps_root / name
        if in_use and clone.is_dir() and Path(in_use).resolve() != clone.resolve():
            check(False, '', f'existem duas arvores de {name}: a usada e '
                             f'{in_use} (via {variable}); a de {clone} nao e '
                             'usada por nada — compilar aquela nao tem efeito',
                  fatal=False)

    selected = profiles.load(args.profile, CONFIG)
    provider = selected['launch']['localization_provider']
    inventory = hardware_inventory()
    check(inventory['model'] is not None,
          f'hardware detectado: {inventory["model"]}',
          'maquina sem identificacao Jetson; validacao de hardware nao executada',
          fatal=False)
    if inventory['model']:
        check('orin nano' in inventory['model'].lower(),
              f'modelo compativel: {inventory["model"]}',
              f'modelo Jetson nao esperado: {inventory["model"]}', fatal=False)
        check(inventory['memory_gib'] and inventory['memory_gib'] >= 7.0,
              f'RAM detectada: {inventory["memory_gib"]} GiB',
              f'RAM detectada insuficiente: {inventory["memory_gib"]} GiB')
        check(inventory['jetpack'] or inventory['l4t'],
              f'JetPack={inventory["jetpack"]}, L4T={inventory["l4t"]}',
              'versao de JetPack/L4T nao detectada')
    check(provider_available(provider), f'provider {provider} disponivel',
          f'provider {provider} ausente; perfil {args.profile} nao pode iniciar')
    if provider == 'cuvslam':
        check(distro == 'humble', 'cuVSLAM fixado em ROS 2 Humble',
              'cuVSLAM release-3.2 exige ROS 2 Humble; Jazzy nao e aceito')
        if inventory['model']:
            compatible_l4t = inventory['l4t'] and inventory['l4t'].startswith(('36.4', '36.5'))
            check(compatible_l4t,
                  f'L4T {inventory["l4t"]} compativel com JetPack 6.1/6.2',
                  f'L4T {inventory["l4t"]!r} fora da faixa JetPack 6.1/6.2')
    if provider == 'zed_sdk':
        check(bool(inventory['zed_sdk']), f'ZED SDK {inventory["zed_sdk"]}',
              'ZED SDK nao detectado')
    check((ROOT / 'maps' / 'arena.db').is_file(), 'maps/arena.db presente',
          'maps/arena.db ausente: sim_mapping precisa gerar antes de sim_localization',
          fatal=False)
    check(os.environ.get('DISPLAY'), f'DISPLAY={os.environ.get("DISPLAY")}',
          'sem DISPLAY: as cameras do Gazebo nao renderizam e o smoke test '
          'falha em "cameras". Rode com DISPLAY de um X ativo ou instale xvfb.',
          fatal=False)

    built = ROOT / 'install' / 'imav_bringup'
    check(built.is_dir(), 'workspace compilado',
          'install/imav_bringup ausente: rode ./tools/imav build')

    # Nome de pacote repetido faz o colcon recusar a compilacao INTEIRA com
    # "Duplicate package names not supported" — e a mensagem nao diz que o
    # culpado e uma copia perdida. Aqui ele aparece antes de custar um build.
    for name, paths in sorted(workspace_packages().items()):
        if len(paths) > 1:
            check(False, '', f'pacote {name} declarado em {len(paths)} lugares: '
                             + ', '.join(paths) + ' — remova a copia sobrando',
                  fatal=False)

    for name in profiles.available(CONFIG):
        try:
            profile = profiles.load(name, CONFIG)
        except profiles.ProfileError as error:
            problems.append(f'perfil {name}: {error}')
            say('x', RED, f'perfil {name} invalido')
            continue
        say('v', GREEN, f'perfil {name} valido ({profile["target"]})')

    for port_name in ('dds_port', 'gazebo_port'):
        try:
            port = profiles.load(args.profile, CONFIG)['launch'][port_name]
        except (profiles.ProfileError, KeyError):
            continue
        check(port_free(port, udp=port_name=='dds_port'), f'porta {port_name}={port} livre',
              f'porta {port_name}={port} ocupada: outra execucao pode estar de pe',
              fatal=False)

    print()
    if problems:
        say('x', RED, f'{len(problems)} problema(s) impeditivo(s), '
                      f'{len(warnings)} aviso(s)')
        return 1
    say('v', GREEN, f'tudo pronto ({len(warnings)} aviso(s))')
    return 0


def cmd_build(args):
    command = ['colcon', 'build', '--symlink-install',
               '--cmake-args', '-DCMAKE_BUILD_TYPE=RelWithDebInfo']
    if args.packages:
        command += ['--packages-select'] + args.packages
    say('>', GREEN, ' '.join(command))
    environment = dict(os.environ)
    own_install = str((ROOT / 'install').resolve())
    for name in ('AMENT_PREFIX_PATH', 'CMAKE_PREFIX_PATH', 'COLCON_PREFIX_PATH',
                 'PYTHONPATH', 'LD_LIBRARY_PATH'):
        if name in environment:
            environment[name] = os.pathsep.join(
                entry for entry in environment[name].split(os.pathsep)
                if entry and not str(Path(entry).resolve()).startswith(own_install))
    return subprocess.call(command, cwd=str(ROOT), env=environment)


def _launch_arguments(args, run_dir):
    arguments = [f'run_dir:={run_dir}']
    for name in ('gui', 'world', 'localization_mode', 'mission', 'use_sim_time'):
        value = getattr(args, name, None)
        if value is not None:
            arguments.append(f'{name}:={value}')
    return arguments


def cmd_sim(args):
    profiles = load_profiles_module()
    profile = profiles.load(args.profile, CONFIG)
    run_dir = new_run(args.profile, 'sim')
    metadata(run_dir, args.profile, 'sim', 'sim')
    say('>', GREEN, f'run {run_dir.name}')
    arguments = (['imav_bringup', 'sim.launch.py', f'profile:={args.profile}']
                 + _launch_arguments(args, run_dir))
    # `sim` e sessao interativa: quem termina e o Ctrl-C. O teto so existe
    # para nao deixar uma sessao esquecida rodando por dias.
    timeout = args.timeout or 86400.0
    code, _ = launch(run_dir, arguments, timeout)
    say('v' if code == 0 else 'x', GREEN if code == 0 else RED,
        f'execucao terminou com codigo {code}; artefatos em {run_dir}')
    return code


def cmd_test(args):
    if args.suite == 'unit':
        # pytest direto, e nao `colcon test`: a suite cobre o repositorio
        # inteiro (perfis, mundos, invariantes de arquitetura) e nao um
        # pacote de cada vez. Roda sem workspace compilado, de proposito.
        return subprocess.call([sys.executable, '-m', 'pytest', 'tests', '-q'],
                               cwd=str(ROOT))
    profiles = load_profiles_module()
    profile = profiles.load(args.profile, CONFIG)
    run_dir = new_run(args.profile, 'smoke')
    metadata(run_dir, args.profile, 'smoke', 'test smoke')
    say('>', GREEN, f'run {run_dir.name}')
    provider = profile['launch']['localization_provider']
    if not provider_available(provider):
        report = {
            'verdict': 'INCOMPLETE', 'failed': [], 'skipped': ['localization_backend'],
            'checks': {'localization_backend': {
                'result': 'skipped',
                'detail': f'{provider} nao instalado nesta maquina; integracao nao executada'}},
            'wall_time': time.time(),
        }
        (run_dir / 'smoke_report.json').write_text(json.dumps(report, indent=2, sort_keys=True))
        say('x', YELLOW, f'smoke INCOMPLETE: {run_dir / "smoke_report.json"}')
        return 2
    inner = float(profile['launch']['timeout'])
    arguments = ['imav_bringup', 'smoke.launch.py', f'profile:={args.profile}',
                 f'run_dir:={run_dir}', f'timeout:={inner}']
    if args.gui is not None:
        arguments.append(f'gui:={args.gui}')
    if args.skip:
        arguments.append('skip:=' + ','.join(args.skip))
    code, pgid = launch(run_dir, arguments, inner + 120.0)

    report_path = run_dir / 'smoke_report.json'
    if not report_path.is_file():
        say('x', RED, 'smoke_check nao chegou a escrever relatorio; '
                      f'veja {run_dir}/logs/console.log')
        return 1
    report = json.loads(report_path.read_text())
    state = json.loads((run_dir/'run.json').read_text())
    leftovers = [(pid, 'owned process') for pid in owned_processes(state.get('token'))]
    if code != 0:
        report['verdict'] = 'FAIL'
        report.setdefault('failed', []).append('launch_exit_'+str(code))
    report['leftover_processes'] = [f'{pid} {cmd}' for pid, cmd in leftovers]
    if leftovers:
        report['verdict'] = 'FAIL'
        report.setdefault('failed', []).append('leftover_processes')
    report_path.write_text(json.dumps(report, indent=2, sort_keys=True))

    verdict = report['verdict']
    say({'PASS': 'v'}.get(verdict, 'x'), GREEN if verdict == 'PASS' else RED,
        f'smoke {verdict}: {report_path}')
    return {'PASS': 0, 'FAIL': 1}.get(verdict, 2)


def cmd_benchmark(args):
    """Measure the active cuVSLAM run without starting a second stack."""
    run_dir = resolve_run(args.run)
    state_file = run_dir / 'run.json'
    if not state_file.is_file():
        raise RuntimeError(f'{run_dir} has no run.json')
    state = json.loads(state_file.read_text())
    if not owned_processes(state.get('token')):
        raise RuntimeError(f'{run_dir.name} is not active')
    profile = yaml.safe_load((run_dir / 'profile_resolved.yaml').read_text())
    num_cameras = int(profile['cuvslam']['num_cameras'])
    expected_hz = profile['sensors']['camera_hz']
    if num_cameras == 3:
        expected_hz = min(expected_hz, profile['sensors']['down_camera_hz'])
    output = run_dir / 'cuvslam_quality.json'
    command = [sys.executable, str(ROOT / 'tools' / 'measure_cuvslam.py'),
               '--duration', str(args.duration), '--num-cameras', str(num_cameras),
               '--expected-hz', str(expected_hz),
               '--output', str(output)]
    return subprocess.call(command, cwd=str(ROOT))


def cmd_status(args):
    run_dir = resolve_run(args.run)
    state = json.loads((run_dir / 'run.json').read_text()) if (run_dir / 'run.json').is_file() else {}
    print(f'run:   {run_dir}')
    print(f'perfil: {json.loads((run_dir / "metadata.json").read_text())["profile"]}')
    pgid = state.get('pgid')
    if owned_processes(state.get('token')):
        print(f'grupo {pgid}: ATIVO')
        for pid, command in group_members(pgid):
            print(f'  {pid:>7}  {command[:110]}')
    else:
        print(f'grupo {pgid}: encerrado (codigo {state.get("exit_code")})')
    report = run_dir / 'smoke_report.json'
    if report.is_file():
        data = json.loads(report.read_text())
        print(f'smoke: {data["verdict"]}')
        for name, entry in data['checks'].items():
            print(f'  {entry["result"]:8} {name:22} {entry["detail"]}')
    if owned_processes(state.get('token')):
        # Humble's ``ros2 topic echo`` has no --timeout option.  Bound the
        # subprocess itself so an absent graph still returns promptly.
        health = run_text(
            ['ros2', 'topic', 'echo', '/autonomy/health', '--once'], timeout=5)
        print('saude:', (health or 'sem resposta em /autonomy/health').strip()[:400])
    return 0


def cmd_logs(args):
    run_dir = resolve_run(args.run)
    logs = sorted(p for p in (run_dir / 'logs').rglob('*') if p.is_file())
    print(f'logs de {run_dir}:')
    for path in logs:
        print(f'  {path.relative_to(run_dir)}  ({path.stat().st_size} B)')
    console = run_dir / 'logs' / 'console.log'
    if args.follow and console.is_file():
        return subprocess.call(['tail', '-f', str(console)])
    if console.is_file():
        print(f'\n--- ultimas {args.lines} linhas de console.log ---')
        subprocess.call(['tail', '-n', str(args.lines), str(console)])
    return 0


def cmd_console(args):
    run_dir = resolve_run(args.run)
    profile_file = run_dir / 'profile_resolved.yaml'
    if not profile_file.is_file():
        raise SystemExit(f'{profile_file} ausente: a execucao chegou a subir?')
    import yaml
    instance = int(yaml.safe_load(profile_file.read_text())['launch']['instance'])
    # SERIAL2, e nao SERIAL0: a 0 e udpclient na execucao headless, enquanto a
    # 2 e um listener TCP que o SITL deixa livre justamente para cliente extra.
    port = 5762 + 10 * instance
    say('>', GREEN, f'MAVProxy em tcp:127.0.0.1:{port} (instancia {instance})')
    return subprocess.call(['mavproxy.py', '--master', f'tcp:127.0.0.1:{port}',
                            '--console'])


def cmd_down(args):
    stopped = 0
    targets = ([RUNS / d.name for d in RUNS.iterdir() if d.is_dir()]
               if args.all else [resolve_run(args.run)])
    for run_dir in targets:
        state_file = run_dir / 'run.json'
        if not state_file.is_file():
            continue
        state = json.loads(state_file.read_text())
        pgid = state.get('pgid')
        if not owned_processes(state.get('token')):
            continue
        say('>', YELLOW, f'encerrando {run_dir.name} (grupo {pgid})')
        token = state.get('token')
        if not token:
            say('!', YELLOW, 'registro antigo sem token; nao sinalizado')
            continue
        if stop_owned(token,state.get('pid')):
            stopped += 1
            say('v', GREEN, f'{run_dir.name} encerrado')
        else:
            say('x', RED, f'{run_dir.name}: sobrou {group_members(pgid)}')
            return 1
    if args.all:
        for token in orphan_tokens(registered_tokens()):
            say('>', YELLOW, f'encerrando execucao orfa (token {token[:8]}...): '
                             'o diretorio do run sumiu com a pilha no ar')
            if stop_owned(token):
                stopped += 1
                say('v', GREEN, 'orfa encerrada')
            else:
                say('x', RED, 'orfa nao encerrou')
                return 1
    if not stopped:
        say('v', GREEN, 'nada em execucao registrado por este CLI')
    return 0


def cmd_bootstrap(args):
    """Clona dependencia ausente. Nunca move, apaga ou altera arvore existente."""
    import yaml
    root = Path(os.environ.get('IMAV_DEPS_ROOT', Path.home() / 'imav2026_deps'))
    repositories = yaml.safe_load(
        (ROOT / 'dependencies' / 'imav.repos').read_text())['repositories']
    optional_vio = {'isaac_ros_visual_slam', 'zed-ros2-wrapper'}
    root.mkdir(parents=True, exist_ok=True)
    for name, spec in repositories.items():
        if name in optional_vio and not args.with_vio:
            say('!', YELLOW, f'{name} opcional: use --with-vio para clonar')
            continue
        target = root / name
        if target.exists():
            say('v', GREEN, f'{name} ja existe em {target}: intocado')
            continue
        say('>', GREEN, f'clonando {name} -> {target}')
        if args.dry_run:
            continue
        subprocess.check_call(['git', 'clone', spec['url'], str(target)])
        # switch --detach, e nao checkout: o commit fixado nao e um branch, e
        # ficar em HEAD destacado aqui e o comportamento desejado — a
        # dependencia tem de ficar exatamente no commit de dependencies/.
        # advice.detachedHead=false cala o aviso de quatro paragrafos que o
        # git imprime nesse caso; ele nao se aplica a um checkout fixado.
        subprocess.check_call(['git', '-C', str(target), '-c',
                               'advice.detachedHead=false', 'switch', '--detach',
                               spec['version']])
        subprocess.call(['git', '-C', str(target), 'submodule', 'update',
                         '--init', '--recursive'])
    say('!', YELLOW, 'compilacao das dependencias nao e automatica; ver docs/setup.md')
    return 0


def main():
    parser = argparse.ArgumentParser(prog='imav', description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest='command', required=True)

    doctor = sub.add_parser('doctor', help='valida ambiente, dependencias e perfis')
    doctor.add_argument('--profile', default='sim_cuvslam')
    doctor.set_defaults(func=cmd_doctor)

    build = sub.add_parser('build', help='colcon build com opcoes consistentes')
    build.add_argument('--packages', nargs='*')
    build.set_defaults(func=cmd_build)

    simulate = sub.add_parser('sim', help='sobe a pilha completa de simulacao')
    simulate.add_argument('--profile', default='sim_cuvslam')
    simulate.add_argument('--gui', choices=['true', 'false'])
    simulate.add_argument('--world')
    simulate.add_argument('--localization-mode', dest='localization_mode',
                          choices=['local', 'mapping'])
    simulate.add_argument('--mission')
    simulate.add_argument('--use-sim-time', dest='use_sim_time', choices=['true', 'false'])
    simulate.add_argument('--timeout', type=float, help='teto em segundos do processo inteiro')
    simulate.set_defaults(func=cmd_sim)

    test = sub.add_parser('test', help='smoke test ou testes unitarios')
    test.add_argument('suite', choices=['smoke', 'unit'])
    test.add_argument('--profile', default='sim_cuvslam')
    test.add_argument('--gui', choices=['true', 'false'],
                      help='abre o Gazebo durante o smoke; padrao false')
    test.add_argument('--skip', nargs='*', default=[],
                      help='checagens a pular; o veredito vira INCOMPLETE')
    test.set_defaults(func=cmd_test)

    benchmark = sub.add_parser('benchmark', help='mede a qualidade do cuVSLAM ativo')
    benchmark.add_argument('suite', choices=['cuvslam'])
    benchmark.add_argument('--duration', type=float, default=30.0)
    benchmark.add_argument('--run')
    benchmark.set_defaults(func=cmd_benchmark)

    status = sub.add_parser('status', help='processos e saude da execucao')
    status.add_argument('--run')
    status.set_defaults(func=cmd_status)

    logs = sub.add_parser('logs', help='logs da execucao')
    logs.add_argument('--run')
    logs.add_argument('--follow', action='store_true')
    logs.add_argument('--lines', type=int, default=40)
    logs.set_defaults(func=cmd_logs)

    console = sub.add_parser('console', help='MAVProxy interativo na instancia do run')
    console.add_argument('--run')
    console.set_defaults(func=cmd_console)

    down = sub.add_parser('down', help='encerra os processos de uma execucao')
    down.add_argument('--run')
    down.add_argument('--all', action='store_true')
    down.set_defaults(func=cmd_down)

    shell = sub.add_parser('shell', help='bash interativo com o ambiente carregado')
    shell.set_defaults(func=cmd_shell)

    env = sub.add_parser('env', help='imprime o ambiente para source <(./tools/imav env)')
    env.set_defaults(func=cmd_env)

    bootstrap = sub.add_parser('bootstrap', help='clona dependencias ausentes')
    bootstrap.add_argument('--dry-run', action='store_true')
    bootstrap.add_argument('--with-vio', action='store_true',
                           help='inclui os repositorios opcionais Isaac ROS e ZED wrapper')
    bootstrap.set_defaults(func=cmd_bootstrap)

    args = parser.parse_args()
    try:
        return args.func(args)
    except (OSError, ValueError, RuntimeError) as error:
        print(f'imav: {error}', file=sys.stderr)
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
