"""Regression cases found during the foundation audit. No flight command is sent."""
import importlib.util
import json
import math
import time
from types import SimpleNamespace as NS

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
    fake = NS(command=String(data=json.dumps(raw)),received=time.monotonic(),
              settings={'timeout':0.3,'max_speed':0.35,'max_yaw_rate':0.35},
              zero=TwistStamped,healthy=lambda:True,count_publishers=lambda _:1,
              now=lambda:10.2,pub=NS(publish=output.append))
    fake.proposal=lambda msg,received,timeout:Base.proposal(fake,msg,received,timeout)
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
