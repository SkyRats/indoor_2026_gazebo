"""Aligns on the window by image bearing and advances. Proposes, never commands.

This is the first behaviour node in the repository, so it is also the first
real exercise of `/autonomy/proposals/*` -> arbiter -> shield -> bridge. It
publishes a `precision` proposal and nothing else; it never touches
`/ap/cmd_vel`, and it never arms or changes mode.

Why bearing and not a waypoint. Flying along the ray to the window centre
reaches the centre whatever the window's orientation, so the normal is not
needed at all. A waypoint approach needs it: entry = centre - normal x 0.6 m
turns 16 deg of normal error into 165 mm of lateral displacement, which is
more than the whole 133 mm clearance of the blue window. The hard-to-measure
quantity was only hard to measure because the architecture asked for it.

Vertical is not ours to command. The bridge's envelope is horizontal plus
yaw, and it drops any proposal carrying vertical velocity, so the height of
the approach is the autopilot's to hold and the vertical bearing error is
reported rather than acted on.

Staging exists because two numbers that decide whether a crossing is possible
have never been measured: lateral control error while translating, and drift
over the blind segment. Each stage produces the number the next one needs, so
`stop_stage` is a real experiment knob and not a debug leftover.

## Adaptador fino

A maquina de estados (estagios, dwell, commit do segmento, entrega por
`handover`) vive em `window_traverse_policy.WindowTraversePolicy`, um modulo
puro sem `rclpy` nem tipos de mensagem — testavel sem ROS instalado. Este no
so faz o que a politica nao pode fazer sozinha: falar com o ROS (parametros,
publishers, subscriptions), converter mensagens recebidas em dados simples, e
publicar o resultado da decisao.
"""
import json
import math
import time

import rclpy
from ardupilot_msgs.msg import Status
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from std_msgs.msg import String
from std_srvs.srv import SetBool

from .window_traverse_policy import WindowTraversePolicy, STAGES, confidence
from ..runtime import Base, finite_odom, stamp_seconds

__all__ = ['WindowTraverse', 'STAGES', 'confidence', 'main']


class WindowTraverse(Base, WindowTraversePolicy):
    def __init__(self):
        super().__init__('window_traverse', [
            'align_gain', 'lateral_tolerance', 'coast_timeout',
            'approach_speed', 'cruise_speed', 'slow_distance',
            'crossing_speed', 'max_lateral_speed', 'lateral_damping', 'lateral_bias_m', 'vertical_bias_m',
            'standoff', 'blind_distance', 'detection_timeout', 'proposal_ttl',
            'align_distance', 'distance_tolerance', 'vertical_tolerance',
            'hold_duration', 'acquisition_range', 'association_distance',
            'max_vertical_speed', 'search_retreat_m'])
        self.declare_parameter('stop_stage', rclpy.Parameter.Type.STRING)
        stop_stage = self.get_parameter('stop_stage').value
        self.declare_parameter('handover', rclpy.Parameter.Type.BOOL)
        handover = self.get_parameter('handover').value
        WindowTraversePolicy.__init__(self, self.settings, stop_stage, handover)
        self.pub = self.create_publisher(String, '/autonomy/proposals/precision', 10)
        self.status = self.create_publisher(String, '/autonomy/precision/status', 10)
        self.create_subscription(String, '/perception/window_track',
                                 self.on_window_track, 10)
        self.create_subscription(String, '/autonomy/tubes/status', self.on_tubes, 10)
        self.create_subscription(String, '/autonomy/room_inspect/status', self.on_room, 10)
        self.create_subscription(Status, '/ap/status', self.on_ap,
                                 qos_profile_sensor_data, raw=True)
        self.create_subscription(Odometry, '/localization/odom', self.on_odom,
                                 qos_profile_sensor_data)
        self.create_service(SetBool, '/autonomy/precision/enable', self.enable)
        self.tick(self.update)

    # ---- entradas: conversao de mensagem ROS para dados simples ----------

    def on_ap(self, raw):
        try:
            self.ap = deserialize_message(raw, Status)
            self.ap_at = time.monotonic()
        except Exception:
            return

    def on_odom(self, msg):
        if (msg.header.frame_id == 'odom' and msg.child_frame_id == 'base_link'
                and finite_odom(msg, 1.0)
                and 0 <= self.now()-stamp_seconds(msg.header.stamp) < .5):
            self.odom, self.odom_at = msg, time.monotonic()

    # ---- laco: I/O apenas; a decisao e da WindowTraversePolicy ------------

    def update(self):
        velocity, note = self.step()
        if velocity is not None:
            self.pub.publish(String(data=json.dumps({
                'source': 'precision', 'stamp': self.now(),
                'ttl': self.settings['proposal_ttl'], 'priority': 60,
                'frame': 'base_link', 'mode': 'velocity', 'velocity': list(velocity)})))
        self.report(note, velocity)

    def report(self, note, velocity):
        angles = self.bearing() if self.fresh() else None
        self.status.publish(String(data=json.dumps({
            'stage': self.stage, 'note': note, 'stop_stage': self.stop_stage,
            'handover': self.handover,
            'enabled': self.enabled, 'completed_stages': list(self.completed),
            'flight_ready': self.flight_ready(),
            'health': self.state,
            'ap_recent': time.monotonic()-self.ap_at < 1.0,
            'odom_recent': time.monotonic()-self.odom_at < .5,
            'ap_flying': bool(self.ap is not None and self.ap.flying),
            'ap_mode': self.ap.mode if self.ap is not None else None,
            'window': self.fresh(),
            'target_id': self.target_id,
            'tracking_state': self.tracking_state,
            'measurement_source': self.measurement_source,
            'measurement_stamp': (None if not math.isfinite(self.measurement_stamp)
                                  else self.measurement_stamp),
            'center_uncertainty_m': (None if not math.isfinite(self.track_uncertainty)
                                     else self.track_uncertainty),
            'committed': self.committed,
            'crossings': self.crossings, 'rearmed': self.rearmed,
            'distance_m': self.passage['distance_m'] if self.fresh() else None,
            'confidence': confidence(self.passage) if self.fresh() else None,
            'candidates': self.candidates,
            'bearing_deg': None if angles is None else [math.degrees(a) for a in angles],
            'blind_from_m': self.blind_from, 'blind_travelled_m': self.travelled,
            'rejected': dict(self.rejected),
            'velocity': None if velocity is None else list(velocity)})))


def main():
    from ..perception.rgbd_nodes import run
    run(WindowTraverse)
