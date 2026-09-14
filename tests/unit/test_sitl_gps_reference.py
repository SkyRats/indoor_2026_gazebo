import math

import pytest

from conftest import CONFIG, ROOT
from imav_bringup import profiles


def test_gps_profile_is_sim_only_and_does_not_change_visual_profile():
    schema = profiles.load_schema(CONFIG)
    gps = profiles.load('sim_m1_gps_hover', CONFIG)
    visual = profiles.load('sim_m1_traverse', CONFIG)
    assert gps['launch']['localization_provider'] == 'sitl_gps'
    assert visual['launch']['localization_provider'] == 'cuvslam'
    assert visual['odometry_adapter']['max_covariance'] == 1.0
    hardware = profiles.load('hardware_precision', CONFIG)
    hardware['launch']['localization_provider'] = 'sitl_gps'
    assert any('sitl_gps' in error for error in profiles.validate(hardware, schema))
    gps['launch']['localization_mode'] = 'mapping'
    assert profiles.validate(gps, schema)


def test_sitl_gps_parameters_disable_feedback_and_gps_clock_epoch():
    text = (CONFIG/'ardupilot/sitl_gps_test.parm').read_text()
    params = {}
    for line in text.splitlines():
        fields = line.split('#')[0].split()
        if len(fields) == 2:
            params[fields[0]] = fields[1]
    assert params['VISO_TYPE'] == '0'
    assert params['GPS1_TYPE'] == '1'
    assert params['EK3_SRC1_POSXY'] == params['EK3_SRC1_VELXY'] == '3'
    assert params['EK3_SRC1_YAW'] == '1'
    assert params['BRD_RTC_TYPES'] == '0'
    assert 'RTC_TYPES' not in params


def test_gps_backend_never_consumes_truth_or_visual_odometry():
    text = (ROOT/'src/imav_localization/imav_localization/sitl_gps_reference.py').read_text()
    assert '/ap/pose/filtered' in text and '/ap/navsat' in text
    assert '/link_states' not in text and '/model_states' not in text
    assert '/localization/observer/odom' not in text
    assert 'create_publisher(Transform' not in text


def test_lateral_wire_compensation_does_not_change_proposal_contract():
    pytest.importorskip('rclpy')
    import json
    import time
    from types import SimpleNamespace as NS
    from std_msgs.msg import String
    from geometry_msgs.msg import TwistStamped
    from imav_autonomy.runtime import Base, VehicleCommandBridge
    raw = {'source': 'precision', 'stamp': 10., 'ttl': .3, 'priority': 60,
           'frame': 'base_link', 'mode': 'velocity', 'velocity': [.1, .2, 0., .1]}
    output = []
    fake = NS(command=String(data=json.dumps(raw)), received=time.monotonic(),
              invert_body_y=True, settings={'timeout': .3, 'max_speed': .35, 'max_yaw_rate': .35, 'max_climb_rate': .4},
              healthy=lambda: True, count_publishers=lambda _: 1, zero=TwistStamped,
              now=lambda: 10., pub=NS(publish=output.append))
    fake.dormant = lambda received: Base.dormant(fake, received)
    fake.proposal = lambda msg, received, timeout: Base.proposal(fake, msg, received, timeout)
    VehicleCommandBridge.update(fake)
    assert output[-1].twist.linear.y == -.2
    assert json.loads(fake.command.data)['velocity'][1] == .2
    fake.invert_body_y = False
    VehicleCommandBridge.update(fake)
    assert output[-1].twist.linear.y == .2


def inputs():
    pytest.importorskip('rclpy')
    from geometry_msgs.msg import PoseStamped, TwistStamped
    from sensor_msgs.msg import NavSatFix
    pose, velocity, fix = PoseStamped(), TwistStamped(), NavSatFix()
    pose.header.frame_id = velocity.header.frame_id = 'base_link'
    pose.header.stamp.sec = velocity.header.stamp.sec = 12
    pose.pose.orientation.z = pose.pose.orientation.w = math.sqrt(.5)
    velocity.twist.linear.y = 2.0  # ENU north -> body forward at yaw +90 degrees
    fix.status.status = 0
    fix.position_covariance_type = 2
    fix.position_covariance = [4., 0., 0., 0., 4., 0., 0., 0., 9.]
    return pose, velocity, fix


def test_ap_reference_preserves_stamp_and_rotates_enu_velocity_into_body():
    pose, velocity, fix = inputs()
    from imav_localization.sitl_gps_reference import compose
    out = compose(pose, velocity, fix, .01)
    assert out.header.stamp == pose.header.stamp
    assert out.header.frame_id == 'odom' and out.child_frame_id == 'base_link'
    assert out.twist.twist.linear.x == pytest.approx(2.)
    assert out.twist.twist.linear.y == pytest.approx(0.)
    assert list(out.pose.covariance[::7]) == [4., 4., 9., .01, .01, .01]
    assert pose.header.frame_id == 'base_link'  # original message untouched


@pytest.mark.parametrize('failure', ['no_fix', 'unknown_cov', 'nan', 'frame', 'quaternion'])
def test_invalid_ap_reference_cannot_produce_canonical_odometry(failure):
    pose, velocity, fix = inputs()
    from imav_localization.sitl_gps_reference import compose
    if failure == 'no_fix':
        fix.status.status = -1
    elif failure == 'unknown_cov':
        fix.position_covariance_type = 0
    elif failure == 'nan':
        velocity.twist.linear.x = math.nan
    elif failure == 'frame':
        pose.header.frame_id = 'unexpected'
    else:
        pose.pose.orientation.w = 0.
    assert compose(pose, velocity, fix, .01) is None


# ---- desvio de relogio AP <-> /clock ---------------------------------------

def test_clock_offset_is_the_recent_minimum_and_forgets_old_samples():
    """Latencia de transporte nunca e negativa: o minimo recente e o desvio."""
    from imav_localization.sitl_gps_reference import ClockOffset
    offset = ClockOffset(window=2.0)
    assert offset.update(0.0, .10) == pytest.approx(.10)
    assert offset.update(1.0, .12) == pytest.approx(.10)   # pico nao abaixa
    assert offset.update(2.5, .13) == pytest.approx(.12)   # amostra de t=0 saiu
    assert offset.update(2.6, .09) == pytest.approx(.09)   # deriva para tras tambem


def reference(now, timeout=.5):
    pytest.importorskip('rclpy')
    import time
    from types import SimpleNamespace as NS, MethodType
    from imav_localization.sitl_gps_reference import SITLGPSReference, ClockOffset
    _, velocity, fix = inputs()
    fix.header.stamp.sec = 12                       # inputs() so carimba pose e velocidade
    out, status = [], []
    fake = NS(velocity=velocity, fix=fix, velocity_at=time.monotonic(), fix_at=time.monotonic(),
              last_stamp=-math.inf, last_out_stamp=-math.inf, timeout=timeout, variance=.01,
              clock_offset=ClockOffset(), pub=NS(publish=out.append),
              status=NS(publish=status.append), now=lambda: now[0])
    for name in ('on_pose', 'report'):
        setattr(fake, name, MethodType(getattr(SITLGPSReference, name), fake))
    return fake, out, status


def pose_at(seconds):
    pose, _, _ = inputs()
    pose.header.stamp.sec = int(seconds)
    pose.header.stamp.nanosec = int(round((seconds-int(seconds))*1e9))
    return pose


def test_a_drifted_ap_clock_beyond_the_timeout_still_produces_the_reference():
    """Medido: 0 ms no arranque, 530 ms aos 14 min, taxas normais. Sem
    compensacao o no calava aos 500 ms e a pilha caia em HOLD."""
    import json
    now = [12.53]                                   # AP 530 ms atras do /clock
    fake, out, status = reference(now)
    fake.on_pose(pose_at(12.0))
    assert len(out) == 1
    published = out[0].header.stamp.sec+out[0].header.stamp.nanosec/1e9
    assert published == pytest.approx(12.53, abs=1e-6)
    report = json.loads(status[-1].data)
    assert report['state'] == 'OK'
    assert report['clock_offset_s'] == pytest.approx(.53)
    assert report['latency_s'] == pytest.approx(0., abs=1e-6)
    now[0] = 12.5664                                # proxima amostra, deriva +0.4 ms
    fake.velocity.header.stamp.sec = fake.fix.header.stamp.sec = 12
    fake.on_pose(pose_at(12.036))
    assert len(out) == 2
    later = out[1].header.stamp.sec+out[1].header.stamp.nanosec/1e9
    assert later > published


def test_real_latency_is_not_hidden_by_the_clock_compensation():
    """O desvio e o minimo; um atraso de verdade continua a ser rejeitado."""
    import json
    now = [12.53]
    fake, out, status = reference(now)
    fake.on_pose(pose_at(12.0))
    assert len(out) == 1
    now[0] = 13.17                                  # 0.6 s de atraso real
    fake.on_pose(pose_at(12.04))
    assert len(out) == 1
    assert json.loads(status[-1].data)['state'] == 'STALE'
    assert json.loads(status[-1].data)['latency_s'] == pytest.approx(.6)


def test_no_offset_is_sampled_before_the_simulation_clock_exists():
    """Sem /clock o relogio rclpy vale 0; amostrar ai poria -stamp no minimo
    e o no carimbaria o passado durante a janela inteira."""
    now = [0.0]
    fake, out, status = reference(now)
    fake.on_pose(pose_at(12.0))
    assert out == [] and status == [] and not fake.clock_offset.samples
    now[0] = 12.53
    fake.on_pose(pose_at(12.036))
    assert len(out) == 1 and fake.clock_offset.value == pytest.approx(.494)
