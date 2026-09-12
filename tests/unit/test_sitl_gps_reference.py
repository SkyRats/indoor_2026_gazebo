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
