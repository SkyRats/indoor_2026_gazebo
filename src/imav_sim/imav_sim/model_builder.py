"""Gera o SDF do drone a partir do template e do perfil da execucao.

O SDF nao le YAML, e os parametros de sensor (resolucao do LiDAR, taxa da
camera, portas do SITL) mudam por perfil. Em vez de manter uma copia estatica
por perfil — que divergiria — o modelo e gerado uma vez por execucao dentro do
diretorio do run, e o run guarda o arquivo gerado como evidencia do que rodou.
"""
from pathlib import Path
from string import Template

from ament_index_python.packages import get_package_share_directory

#: Portas base do SITL; a instancia N soma 10*N (AP_HAL_SITL/SITL_cmdline.cpp).
FDM_PORT_IN_BASE = 9002
FDM_PORT_OUT_BASE = 9003

#: Topicos canonicos e o desvio usado quando ha injecao de falhas.
CANONICAL = {'scan': '/scan', 'range': '/range/down'}
RAW = {'scan': '/sim/raw/scan', 'range': '/sim/raw/range/down'}


def sensor_topics(active):
    """Topico de publicacao de cada sensor cru.

    Sem falhas o Gazebo publica direto no topico canonico e nao existe salto
    extra. Com falhas o no de injecao e o dono do topico canonico.
    """
    return RAW if active else CANONICAL


def faults_active(faults):
    return any(float(faults[k]) > 0 for k in (
        'latency', 'jitter', 'dropout', 'noise', 'freeze_duration',
        'lidar_loss_duration', 'odom_loss_duration', 'stereo_offset'))


def build(profile, out_dir, share=None):
    """Escreve <out_dir>/iris_imav/{model.sdf,model.config} e devolve o caminho.

    ``out_dir`` entra no GAZEBO_MODEL_PATH na frente dos modelos do pacote, e
    e por isso que o modelo gerado sombreia qualquer copia antiga.
    """
    share = Path(share or get_package_share_directory('imav_sim'))
    templates = share / 'templates'
    sensors = profile['sensors']
    faults = profile['fault_injection']
    instance = int(profile['launch']['instance'])
    topics = sensor_topics(faults_active(faults))

    values = {
        'camera_width': int(sensors['camera_width']),
        'camera_height': int(sensors['camera_height']),
        'camera_hz': float(sensors['camera_hz']),
        'camera_fov': float(sensors['camera_fov']),
        'down_camera_width': int(sensors['down_camera_width']),
        'down_camera_height': int(sensors['down_camera_height']),
        'down_camera_hz': float(sensors['down_camera_hz']),
        'lidar_samples': int(sensors['lidar_samples']),
        'lidar_hz': float(sensors['lidar_hz']),
        'lidar_min': float(sensors['lidar_min']),
        'lidar_max': float(sensors['lidar_max']),
        'lidar_noise': float(sensors['lidar_noise']),
        'range_hz': float(sensors['range_hz']),
        'range_min': float(sensors['range_min']),
        'range_max': float(sensors['range_max']),
        'range_noise': float(sensors['range_noise']),
        'lidar_topic': topics['scan'],
        'range_topic': topics['range'],
        # A camera direita so desvia quando ha dessincronizacao a injetar:
        # relayar 1280x720 em Python custa caro e nao ha motivo sem falha.
        'right_camera_ns': 'sim/raw/zed_mini' if float(faults['stereo_offset']) > 0 else 'zed_mini',
        'fdm_port_in': FDM_PORT_IN_BASE + 10 * instance,
        'fdm_port_out': FDM_PORT_OUT_BASE + 10 * instance,
        'liftdrag': (templates / 'liftdrag.xml').read_text(),
        'controls': (templates / 'controls.xml').read_text(),
    }

    model_dir = Path(out_dir) / 'iris_imav'
    model_dir.mkdir(parents=True, exist_ok=True)
    sdf = Template((templates / 'iris_imav.sdf.in').read_text()).substitute(values)
    (model_dir / 'model.sdf').write_text(sdf)
    (model_dir / 'model.config').write_text(
        '<?xml version="1.0"?>\n<model>\n'
        '  <name>iris_imav</name>\n  <version>1.0</version>\n'
        '  <sdf version="1.6">model.sdf</sdf>\n'
        '  <description>Gerado por imav_sim.model_builder; nao editar.</description>\n'
        '</model>\n')
    # O modelo gerado inclui model://imav_iris_small; o Gazebo procura pelo
    # GAZEBO_MODEL_PATH, entao a copia do pacote continua valendo.
    return model_dir


def main():
    import argparse
    import json
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--profile', required=True, help='YAML de perfil ja resolvido')
    parser.add_argument('--out', required=True, help='diretorio de saida')
    args = parser.parse_args()
    import yaml
    profile = yaml.safe_load(Path(args.profile).read_text())
    print(json.dumps({'model_dir': str(build(profile, args.out))}))
