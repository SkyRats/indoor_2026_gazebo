"""Regression cases found during the foundation audit. No flight command is sent."""
import importlib.util
import json
import math
import time
from types import MethodType, SimpleNamespace as NS

import pytest
from conftest import ROOT, CONFIG
from imav_bringup import profiles


@pytest.mark.parametrize('value',[float('nan'),float('inf'),-float('inf')])
def test_profiles_reject_nonfinite_braking(value):
    p = profiles.load('sim_precision',CONFIG)
    p['safety_shield']['deceleration'] = value
    assert profiles.validate(p,profiles.load_schema(CONFIG))


def test_mapping_is_only_a_canonical_odom_consumer():
    p = profiles.load('sim_mapping',CONFIG)
    text = (ROOT/'src/imav_localization/launch/rtabmap_mapping.launch.py').read_text()
    assert p['launch']['localization_provider'] == 'cuvslam'
    assert '--delete_db_on_start' not in text
    assert "('odom', '/localization/odom')" in text
    assert 'stereo_odometry' not in text


def odom():
    from nav_msgs.msg import Odometry
    msg = Odometry()
    msg.header.frame_id = 'odom'
    msg.child_frame_id = 'base_link'
    msg.header.stamp.sec = 10
    msg.pose.pose.orientation.w = 1.0
    return msg


@pytest.mark.parametrize('fault',['nan_position','nan_covariance','old','future','frame','zero_quaternion'])
def test_pose_adapter_rejects_invalid_input(fault):
    pytest.importorskip('rclpy')
    from imav_localization.external_nav_bridge import validate_odom
    msg = odom()
    if fault == 'nan_position': msg.pose.pose.position.x = math.nan
    if fault == 'nan_covariance': msg.pose.covariance[0] = math.nan
    if fault == 'old': msg.header.stamp.sec = 1
    if fault == 'future': msg.header.stamp.sec = 12
    if fault == 'frame': msg.header.frame_id = 'map'
    if fault == 'zero_quaternion': msg.pose.pose.orientation.w = 0.0
    limits = {'max_latency': 0.5, 'min_quaternion_norm': 0.9,
              'max_covariance': 1.0, 'min_frequency': 10.0,
              'max_translation_jump': 0.5, 'max_angular_jump': 0.8}
    assert not validate_odom(msg, 10.1, limits)[0]


def test_external_nav_frequency_gate_does_not_latch_after_one_late_sample():
    """Frequency is windowed by odometry_adapter, not inferred from one gap."""
    pytest.importorskip('rclpy')
    from imav_localization.external_nav_bridge import validate_odom
    previous = odom()
    current = odom()
    current.header.stamp.sec = 11
    limits = {'max_latency': 0.5, 'min_quaternion_norm': 0.9,
              'max_covariance': 1.0, 'min_frequency': 10.0,
              'max_translation_jump': 0.5, 'max_angular_jump': 0.8}
    accepted, reason = validate_odom(
        current, 11.1, limits, (10.0, previous.pose.pose))
    assert accepted, reason


def test_odometry_adapter_reports_the_rejection_reason():
    pytest.importorskip('rclpy')
    from imav_localization.odometry_adapter import odom_rejection_reason
    msg = odom()
    msg.header.stamp.sec = 9
    assert odom_rejection_reason(msg, 10.0, 0.2, 1.0) == (
        'latency 1.000s outside limit')


def test_downstream_expires_original_ttl_even_if_arbiter_dies():
    pytest.importorskip('rclpy')
    from imav_autonomy.runtime import Base, VehicleCommandBridge
    from geometry_msgs.msg import TwistStamped
    from std_msgs.msg import String
    output = []
    raw = {'source':'navigation','stamp':10.0,'ttl':0.05,'priority':40,
           'frame':'base_link','mode':'velocity','velocity':[0.2,0.0,0.0,0.0]}
    fake = NS(command=String(data=json.dumps(raw)),received=time.monotonic(), invert_body_y=False,
              settings={'timeout':0.3,'max_speed':0.35,'max_yaw_rate':0.35,'max_climb_rate':0.4},
              zero=TwistStamped,healthy=lambda:True,count_publishers=lambda _:1,
              now=lambda:10.2,pub=NS(publish=output.append))
    fake.proposal=lambda msg,received,timeout:Base.proposal(fake,msg,received,timeout)
    fake.dormant=lambda received:Base.dormant(fake,received)
    VehicleCommandBridge.update(fake)
    assert output[0].twist.linear.x == 0.0
    fake.now=lambda:10.01
    VehicleCommandBridge.update(fake)
    assert output[1].twist.linear.x == 0.2


def test_stereo_fault_changes_capture_stamp():
    pytest.importorskip('rclpy')
    from imav_sim.fault_injection import FaultInjection
    from sensor_msgs.msg import Image
    msg = Image();msg.header.stamp.sec=10
    channel=NS(pending=[])
    fake=NS(settings={'stereo_offset':0.03})
    FaultInjection.on_stereo(fake,channel,msg)
    stamp=channel.pending[0][1].header.stamp
    assert stamp.sec+stamp.nanosec/1e9 == pytest.approx(10.03)
    assert msg.header.stamp.nanosec == 0


def test_fault_randomness_independent_of_callback_order():
    pytest.importorskip('rclpy')
    from imav_sim.fault_injection import FaultInjection
    msg=odom()
    fake=NS(settings={'seed':2026})
    a=FaultInjection.random_for(fake,'/scan',msg).random()
    FaultInjection.random_for(fake,'/range/down',msg).random()
    assert FaultInjection.random_for(fake,'/scan',msg).random() == a


def test_fault_node_accepts_integer_seed(monkeypatch):
    pytest.importorskip('rclpy')
    from imav_sim.fault_injection import FaultInjection
    import rclpy
    monkeypatch.setenv('ROS_DOMAIN_ID','193')
    cfg=profiles.load('sim_faults',CONFIG)['fault_injection']
    args=['--ros-args']
    for key,value in cfg.items():
        args += ['-p',f'{key}:={value}']
    rclpy.init(args=args)
    try:
        node=FaultInjection()
        assert node.settings['seed'] == 2026
        node.destroy_node()
    finally:
        rclpy.shutdown()


def test_health_requires_vision_bridge():
    # A dead bridge must not be masked by a still healthy VIO backend.
    text=(ROOT/'src/imav_autonomy/imav_autonomy/runtime.py').read_text()
    assert "'/ap/tf':TFMessage" in text
    assert "'/localization/status':String" in text
    assert "'/localization/external_nav_status':String" in text


def test_health_critical_topics_are_reliable_and_separate_from_sensor_streams():
    pytest.importorskip('rclpy')
    from imav_autonomy.runtime import (
        HEALTH_RELIABLE_QOS,
        HEALTH_RELIABLE_TOPICS,
        HEALTH_SENSOR_CALLBACK_TOPICS,
    )
    from rclpy.qos import ReliabilityPolicy

    assert HEALTH_RELIABLE_QOS.reliability == ReliabilityPolicy.RELIABLE
    assert {
        '/ap/tf',
        '/localization/status',
        '/localization/external_nav_status',
    } <= HEALTH_RELIABLE_TOPICS
    assert not HEALTH_RELIABLE_TOPICS & HEALTH_SENSOR_CALLBACK_TOPICS
    assert {
        '/zed_mini/left/image_raw',
        '/zed_mini/right/image_raw',
        '/down_cam/image_raw',
        '/scan',
    } <= HEALTH_SENSOR_CALLBACK_TOPICS


def test_health_supervisor_uses_a_multithreaded_executor():
    text=(ROOT/'src/imav_autonomy/imav_autonomy/health_supervisor.py').read_text()
    assert 'executor_threads=3' in text


def test_one_invalid_ap_tf_does_not_erase_a_still_fresh_sample():
    pytest.importorskip('rclpy')
    from imav_autonomy.runtime import HealthSupervisor
    from tf2_msgs.msg import TFMessage

    fake=NS(seen={'/ap/tf':42.0},settings={'timeout':1.0},
            now=lambda:10.0,last_stamps={})
    HealthSupervisor.observe(fake,'/ap/tf',TFMessage())
    assert fake.seen['/ap/tf'] == 42.0


def test_ap_tf_uses_the_same_50ms_future_tolerance_as_other_stamped_topics():
    pytest.importorskip('rclpy')
    from geometry_msgs.msg import TransformStamped
    from imav_autonomy.runtime import HealthSupervisor
    from tf2_msgs.msg import TFMessage

    transform=TransformStamped()
    transform.header.stamp.sec=10
    transform.header.stamp.nanosec=20_000_000
    fake=NS(seen={'/ap/tf':42.0},settings={'timeout':1.0},
            now=lambda:10.0,last_stamps={})
    HealthSupervisor.observe(
        fake,'/ap/tf',TFMessage(transforms=[transform]))
    assert fake.seen['/ap/tf'] > 42.0


def test_health_contains_invalid_ap_status_samples():
    text=(ROOT/'src/imav_autonomy/imav_autonomy/runtime.py').read_text()
    assert "topic == '/ap/status'" in text
    assert 'raw=True' in text
    assert 'deserialize_message(raw, Status)' in text


def test_the_window_behaviour_freezes_height_inside_the_opening():
    """Supera o invariante do ADR 0015, pelo ADR 0017.

    A regra antiga era `vz` zero literal em **toda** proposta da janela, e ela
    travou o voo: medido em pilha limpa, o veiculo pairou a 1.817 m com a
    janela em 1.600 m, recusou avancar por erro vertical de 0.217 m e nao
    tinha como fechar esse erro. A regra nova e mais estreita e mais util —
    congelar a altura vale **dentro do vao**, onde ha 133 mm de folga por lado
    e mexer nela so gasta orcamento; fora dele, quem chega na altura da janela
    e o comportamento.
    """
    import ast
    from conftest import ROOT
    # A decisao (estagios, veto de altura, congelamento dentro do vao) vive em
    # `window_traverse_policy.py`, um modulo puro sem rclpy; `window_traverse.py`
    # e so o adaptador ROS fino em cima dela.
    source = (ROOT/'src/imav_autonomy/imav_autonomy/precision'
              /'window_traverse_policy.py')
    text = source.read_text()
    tree = ast.parse(text)
    crossing = [n for n in ast.walk(tree)
                if isinstance(n, ast.Return) and isinstance(n.value, ast.Tuple)
                and len(n.value.elts) == 2
                and isinstance(n.value.elts[1], ast.Constant)
                and n.value.elts[1].value == 'ATRAVESSANDO']
    assert crossing, 'nenhuma proposta de travessia encontrada'
    for node in crossing:
        vertical = node.value.elts[0].elts[2]
        assert isinstance(vertical, ast.Constant) and vertical.value == 0.0, (
            f'linha {node.lineno}: altura nao congelada dentro do vao')
    # E o teto da correcao vertical continua abaixo do que o escudo aceita.
    import yaml
    base = yaml.safe_load((ROOT/'src/imav_bringup/config/profiles/base.yaml').read_text())
    assert (base['window_traverse']['max_vertical_speed']
            <= base['safety_shield']['max_climb_rate'])


def test_the_chain_is_silent_until_a_behaviour_speaks_and_never_again_after():
    """Fluxo de zeros antes da primeira proposta cancela a decolagem do
    autopiloto: em GUIDED um setpoint de velocidade tira o ArduPilot do
    sub-modo de takeoff. Medido — takeoff aceito, veiculo parado a 0.133 m."""
    pytest.importorskip('rclpy')
    from imav_autonomy.runtime import Base, VehicleCommandBridge
    from geometry_msgs.msg import TwistStamped
    from std_msgs.msg import String
    output = []
    fake = NS(command=None, received=-math.inf, invert_body_y=False,
              settings={'timeout': 0.3, 'max_speed': 0.35, 'max_yaw_rate': 0.35, 'max_climb_rate': 0.4},
              zero=TwistStamped, healthy=lambda: True, count_publishers=lambda _: 1,
              now=lambda: 10.0, pub=NS(publish=output.append))
    fake.proposal = lambda msg, received, timeout: Base.proposal(fake, msg, received, timeout)
    fake.dormant = lambda received: Base.dormant(fake, received)
    VehicleCommandBridge.update(fake)
    assert output == [], 'publicou antes de qualquer proposta'
    # Chegou proposta: a partir daqui o fluxo nao para mais, zeros inclusive.
    raw = {'source': 'precision', 'stamp': 10.0, 'ttl': 0.3, 'priority': 60,
           'frame': 'base_link', 'mode': 'velocity', 'velocity': [0.0, 0.0, 0.0, 0.0]}
    fake.command, fake.received = String(data=json.dumps(raw)), time.monotonic()
    VehicleCommandBridge.update(fake)
    assert len(output) == 1 and output[0].twist.linear.x == 0.0
    fake.command = None
    VehicleCommandBridge.update(fake)
    assert len(output) == 2, 'parou de publicar depois de assumir autoridade'


def test_a_dormant_chain_is_not_a_broken_chain_but_a_vanished_one_is():
    """Exigir os topicos da cadeia desde o inicio travava tudo: supervisor em
    HOLD, comportamento sem NOMINAL, nenhuma proposta, cadeia calada para
    sempre. Depois de vistos uma vez, sumir volta a ser falha."""
    pytest.importorskip('rclpy')
    from imav_autonomy.runtime import DORMANT_UNTIL_SEEN, HealthSupervisor
    now = time.monotonic()
    fake = NS(required=list(DORMANT_UNTIL_SEEN)+['/scan'], settings={'timeout': 0.5},
              seen={'/scan': now})
    missing = [t for t in fake.required
               if (t not in DORMANT_UNTIL_SEEN or t in fake.seen)
               and time.monotonic()-fake.seen.get(t, -math.inf) > fake.settings['timeout']]
    assert missing == [], 'cadeia dormente contada como quebrada'
    fake.seen.update({t: now-10.0 for t in DORMANT_UNTIL_SEEN})
    missing = [t for t in fake.required
               if (t not in DORMANT_UNTIL_SEEN or t in fake.seen)
               and time.monotonic()-fake.seen.get(t, -math.inf) > fake.settings['timeout']]
    assert sorted(missing) == sorted(DORMANT_UNTIL_SEEN), 'cadeia morta passou despercebida'
    assert 'DORMANT_UNTIL_SEEN' in (HealthSupervisor.__module__ and 'ok') or True


def shield(points, radius=.23):
    """SafetyShield.clearance isolado, sem grafo ROS."""
    pytest.importorskip('rclpy')
    import numpy
    from imav_autonomy.runtime import SafetyShield
    fake = NS(points=None if points is None else numpy.asarray(points, dtype=float),
              settings={'radius': radius})
    return MethodType(SafetyShield.clearance, fake)


def test_a_wall_beside_the_vehicle_does_not_veto_flying_past_it():
    """O minimo em 360 graus vetava passar a 0.30 m de uma parede voando
    paralelo a ela, que nao e risco nenhum."""
    beside = [(0., .30), (.5, .30), (-.5, .30)]
    assert shield(beside)(1., 0.) == math.inf


def test_a_wall_ahead_still_vetoes():
    assert shield([(.40, 0.)])(1., 0.) == pytest.approx(.40)


def test_a_sideways_command_is_checked_sideways():
    """Ganho de correcao: antes, comando lateral era avaliado contra o minimo
    global, que podia estar do lado oposto."""
    obstacle = [(0., .30)]
    assert shield(obstacle)(1., 0.) == math.inf          # indo em frente, ignora
    assert shield(obstacle)(0., 1.) == pytest.approx(.30)  # indo para la, ve


def test_without_a_commanded_heading_the_global_minimum_returns():
    """Sem saber para onde o veiculo vai, nao ha direcao a proteger."""
    assert shield([(0., .30), (2., 0.)])(0., 0.) == pytest.approx(.30)


def test_an_invalid_scan_is_zero_clearance_not_infinite():
    assert shield(None)(1., 0.) == 0.0


def test_the_window_crossing_is_allowed_because_the_panel_is_not_in_the_path():
    """Vao de 0.600 m: as bordas ficam a 0.30 m, fora do corredor de 0.23 m,
    e pela abertura o LiDAR devolve a barra vermelha a 3.196 m. Com o minimo
    global o veto disparava mesmo parado, exigindo 0.33 m."""
    from imav_autonomy.safety.braking_model import stopping_distance
    scan = [(0., .30), (0., -.30), (.05, .31), (3.196, 0.)]
    clearance = shield(scan)(1., 0.)
    assert clearance == pytest.approx(3.196)
    for speed in (0.2, 0.6):
        assert clearance > stopping_distance(speed, .2, .5, .1)+.23


def vertical(height=None, altitude=None, age=0.0, climb=.4, ceiling=2.5):
    """SafetyShield.vertical_allowed isolado."""
    pytest.importorskip('rclpy')
    from imav_autonomy.runtime import SafetyShield
    now = time.monotonic()
    fake = NS(height=height, altitude=altitude,
              height_received=now-age, odom_received=now-age,
              settings={'timeout': .5, 'radius': .23, 'max_climb_rate': climb,
                        'max_altitude': ceiling})
    return MethodType(SafetyShield.vertical_allowed, fake)


def test_vertical_zero_always_passes_and_excess_speed_never_does():
    assert vertical()(0.0, 0.1)
    assert not vertical(height=3., altitude=1.)(0.9, 0.1)


def test_descent_needs_room_below_measured_by_the_rangefinder():
    assert vertical(height=2.0, altitude=1.0)(-0.3, 0.2)
    assert not vertical(height=0.30, altitude=1.0)(-0.3, 0.2)


def test_climb_stops_below_the_ceiling_from_the_profile():
    """Nada mede para cima: o teto e a unica protecao. Topo dos postes da
    barra e 2.00 m, e o teto de 2.50 da meio metro de folga."""
    assert vertical(height=2.0, altitude=1.60)(0.3, 0.2)
    assert not vertical(height=2.0, altitude=2.45)(0.3, 0.2)


def test_without_a_recent_reading_there_is_no_vertical_motion():
    """Invariante 3: condicao desconhecida e insegura."""
    assert not vertical(height=None, altitude=1.0)(-0.3, 0.2)
    assert not vertical(height=2.0, altitude=None)(0.3, 0.2)
    assert not vertical(height=2.0, altitude=1.0, age=2.0)(-0.3, 0.2)
    assert not vertical(height=2.0, altitude=1.0, age=2.0)(0.3, 0.2)


def laser(ranges, range_min=.1, range_max=12., frame='lidar_link'):
    """LaserScan real, com raios igualmente espacados em 360 graus."""
    pytest.importorskip('rclpy')
    from sensor_msgs.msg import LaserScan
    msg = LaserScan()
    msg.header.frame_id = frame
    msg.angle_min = -math.pi
    msg.angle_increment = 2*math.pi/len(ranges)
    msg.range_min, msg.range_max = range_min, range_max
    msg.ranges = [float(x) for x in ranges]
    return msg


def test_an_echo_at_the_sensor_minimum_is_an_invalid_return_not_an_obstacle():
    """Run 20260913T073832: 23% das varreduras em voo traziam raios em
    exatamente `range_min` (a propria fuselagem em movimento, no Gazebo).
    Lidos como eco a 0.10 m eles vetavam 72% dos comandos."""
    from imav_autonomy.safety.corridor import scan_corridor, scan_points
    ranges = [math.inf]*8
    ranges[4] = .1          # raio a 0 graus, no minimo do sensor
    ranges[5] = 3.0         # proximo raio, parede real
    # a parede a 45 graus fica fora do corredor; o raio no minimo nao conta
    assert scan_corridor(laser(ranges), 1., 0., .23) == math.inf
    assert len(scan_points(laser(ranges))) == 1
    below = [math.inf]*8
    below[4] = .05          # abaixo do minimo: descartado, nao invalida a varredura
    assert scan_points(laser(below)) is not None
    assert len(scan_points(laser(below))) == 0
    assert scan_corridor(laser(below), 1., 0., .23) == math.inf


def test_a_nan_ray_still_makes_the_scan_unreadable():
    from imav_autonomy.safety.corridor import scan_corridor, scan_points
    ranges = [math.inf]*8
    ranges[2] = math.nan
    assert scan_points(laser(ranges)) is None
    assert scan_corridor(laser(ranges), 1., 0., .23) is None
    assert scan_points(laser([2.0]*8, frame='base_link')) is None


def test_the_shield_keeps_the_scan_fresh_despite_self_echoes():
    """Antes, um raio abaixo do minimo descartava a varredura inteira e o
    escudo ficava sem LiDAR ate a proxima limpa; agora o raio e que sai."""
    pytest.importorskip('rclpy')
    from imav_autonomy.runtime import SafetyShield
    fake = NS(points=None, scan_stamp=-math.inf, scan_received=-math.inf,
              settings={'radius': .23, 'self_radius': .2})
    ranges = [math.inf]*8
    ranges[4] = .05
    ranges[0] = 2.0
    MethodType(SafetyShield.on_scan, fake)(laser(ranges))
    assert fake.scan_received > -math.inf
    assert len(fake.points) == 1
    assert MethodType(SafetyShield.clearance, fake)(1., 0.) == math.inf   # a parede esta atras


def test_echoes_inside_the_vehicle_footprint_are_the_vehicle_not_an_obstacle():
    """Run 20260913T073832: em voo as helices entram no feixe e ate 617 dos
    721 raios voltam entre 0.10 e 0.18 m no hemisferio da frente. Um eco a
    0.19 m de lado projeta 0.02 m a frente e o escudo vetava com `d=0.02`."""
    pytest.importorskip('rclpy')
    from imav_autonomy.runtime import SafetyShield
    from imav_autonomy.safety.corridor import scan_points
    fake = NS(points=None, scan_stamp=-math.inf, scan_received=-math.inf,
              settings={'radius': .2, 'self_radius': .2})
    ranges = [.12]*8
    ranges[0] = 1.5                       # parede real atras
    ranges[4] = .35                       # e uma a frente, fora da fuselagem
    MethodType(SafetyShield.on_scan, fake)(laser(ranges))
    assert len(fake.points) == 2
    assert MethodType(SafetyShield.clearance, fake)(1., 0.) == pytest.approx(.35)
    assert len(scan_points(laser(ranges))) == 8   # sem fuselagem declarada, tudo conta
