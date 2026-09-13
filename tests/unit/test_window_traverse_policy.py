"""Pure tests for `WindowTraversePolicy`: no rclpy, no message types, no skip.

`tests/unit/test_window_traverse.py` exercises the same behaviour through the
ROS node (`WindowTraverse`), bound onto a fake namespace, and is skipped
whenever `rclpy` is not installed. This file exercises the policy directly by
constructing real `WindowTraversePolicy` instances, so it always runs —
including on this Windows checkout with no ROS at all.
"""
import json
import math
import time
from types import SimpleNamespace as NS

import yaml

from conftest import ROOT
from imav_autonomy.precision.window_traverse_policy import WindowTraversePolicy

PROFILE = yaml.safe_load(
    (ROOT/'src/imav_bringup/config/profiles/base.yaml').read_text())['window_traverse']


def policy(stage='align', stop='traverse', handover=True, **overrides):
    p = WindowTraversePolicy(dict(PROFILE), stop, handover)
    p.stage = stage
    p.enabled = True
    p.now = lambda: 10.
    for key, value in overrides.items():
        setattr(p, key, value)
    return p


def feed(p, stamp=10., **item):
    payload = {
        'schema_version': 1, 'frame_id': 'odom', 'stamp': stamp,
        'tracking_state': item.get('tracking_state', 'GEOMETRY_LOCKED'),
        'measurement_source': item.get('measurement_source', 'GEOMETRY'),
        'target_id': item.get('target_id', 0),
        'measurement_stamp': item.get('measurement_stamp', stamp),
        'center': item.get('center', [2.0, 0.0, 1.6]),
        'center_camera': item.get('center_camera', [0.0, 0.0, item.get('distance', 1.5)]),
        'normal': item.get('normal', [1.0, 0.0, 0.0]),
        'distance_m': item.get('distance', 1.5),
        'center_uncertainty_m': item.get('center_uncertainty_m', .01),
    }
    p.on_window_track(NS(data=json.dumps(payload)))


def odom_at(x, y=0., z=1.6, yaw=0.):
    return NS(pose=NS(pose=NS(position=NS(x=x, y=y, z=z),
                              orientation=NS(x=0., y=0., z=math.sin(yaw/2),
                                             w=math.cos(yaw/2)))))


# ---- coast (piscada) -------------------------------------------------------

def test_coast_does_not_close_the_dwell_or_release_the_stage():
    """Uma leitura ODOM_COAST pode manter o dwell aceso, mas nunca fecha o
    estagio: so uma medicao visual real (GEOMETRY/FRAME) sela a etapa."""
    p = policy('align', stop='traverse')
    feed(p, distance=PROFILE['align_distance'])
    assert p.tracking_state == 'GEOMETRY_LOCKED'
    p.tracking_state = 'ODOM_COAST'
    p.now = lambda: 10.05
    p.stable_since = time.monotonic()-p.settings['hold_duration']-1
    velocity, note = p.behave(.05)
    assert p.stage == 'align' and not p.completed
    assert note.endswith('_ODOM')


# ---- perda antes e depois do commit ---------------------------------------

def test_a_long_loss_before_commit_stops_instead_of_guessing():
    p = policy('align', stop='traverse')
    feed(p, distance=PROFILE['align_distance'])
    p.passage_at = time.monotonic()-p.settings['coast_timeout']-.5
    p.tracking_state = 'LOST'
    p.track_uncertainty = math.inf
    p.now = lambda: 10.+p.settings['coast_timeout']+.5
    assert p.offset() is None
    velocity, note = p.behave(.05)
    assert note == 'JANELA_PERDIDA' and velocity == (0., 0., 0., 0.)


def test_a_loss_after_commit_keeps_going_by_odometry():
    p = policy('traverse', stop='traverse',
               segment_start=(0., 0., 1.6), segment_direction=(1., 0., 0.),
               segment_length=2.0, committed=True,
               odom=odom_at(.5))
    velocity, note = p.behave(.05)
    assert note == 'CEGO_ODOM' and velocity[0] > 0


# ---- target_id nao troca ----------------------------------------------------

def test_target_id_never_switches_once_locked():
    p = policy('align', stop='traverse')
    feed(p, distance=1.5)
    target = p.passage
    assert p.target_id == 0
    p.now = lambda: 10.1
    feed(p, stamp=10.1, distance=1.4, target_id=1, center=[4., -.35, 1.6])
    assert p.passage is target and p.target_id == 0
    assert p.rejected['troca_de_target_id'] == 1
