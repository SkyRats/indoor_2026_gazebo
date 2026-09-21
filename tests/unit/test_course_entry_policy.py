"""Politica pura do course_entry (entrada no percurso, Rulebook V5): sem ROS."""
import math
import time
from types import SimpleNamespace as NS

import pytest

from conftest import CONFIG
from imav_autonomy.mission.course_entry_policy import CourseEntryPolicy, STAGES
from imav_bringup import profiles

PROFILE = profiles.load('sim_m3_circuit', CONFIG)
SETTINGS = dict(PROFILE['course_entry'])


def odom_at(x=0., y=0., yaw=0.):
    return NS(pose=NS(pose=NS(position=NS(x=x, y=y, z=1.37),
                              orientation=NS(x=0., y=0., z=math.sin(yaw/2), w=math.cos(yaw/2)))))


def policy(**overrides):
    p = CourseEntryPolicy(dict(SETTINGS, **overrides))
    p.enabled = True
    p.odom = odom_at()
    return p


def test_the_circuit_profile_launches_the_entry_with_the_v5_offsets():
    assert PROFILE['launch']['course_entry'] is True
    # 2.30 m ate o eixo do percurso - 0.35 m: na arena montada (21/set/2026) o
    # vao azul fica a ESQUERDA do eixo (ADR 0029; era +0.35 -> 2.65, como na
    # figura); 1.0 m do painel.
    assert SETTINGS['right_m'] == pytest.approx(1.95)
    assert SETTINGS['back_m'] == pytest.approx(0.50)
    assert STAGES == ('waiting', 'transit', 'done')


def test_the_first_tick_aims_right_and_back_of_the_takeoff_pose():
    p = policy()
    velocity, note = p.behave()
    assert note == 'INDO_PARA_O_PERCURSO' and p.stage == 'transit'
    assert p.target == pytest.approx((-SETTINGS['back_m'], -SETTINGS['right_m']))
    assert velocity[0] < 0 and velocity[1] < 0, 'para tras e para a direita (y-esquerda positivo)'
    assert velocity[2] == 0., 'a altura fica com o autopiloto'
    assert max(abs(velocity[0]), abs(velocity[1])) <= SETTINGS['speed']


def test_the_target_follows_the_takeoff_heading_not_the_odom_axes():
    p = policy()
    p.odom = odom_at(1., 2., yaw=math.pi/2)
    p.behave()
    # Olhando +Y do odom: a direita e +X do odom, para tras e -Y.
    assert p.target == pytest.approx((1.+SETTINGS['right_m'], 2.-SETTINGS['back_m']))
    velocity, _ = p.behave()
    assert velocity[0] < 0 and velocity[1] < 0, 'no corpo continua sendo para tras e para a direita'


def test_it_hands_over_silently_only_after_settling_on_the_point():
    p = policy(settle_s=0.05)
    p.behave()
    p.odom = odom_at(*p.target)
    velocity, note = p.behave()
    assert note == 'ASSENTANDO' and velocity[:3] == (0., 0., 0.) and p.stage == 'transit'
    time.sleep(0.06)
    assert p.behave()[1] == 'DIANTE_DA_JANELA' and p.stage == 'done'
    assert p.completed == ['transit']
    # `done` cala: o window_traverse publica na mesma fonte.
    assert p.behave() == (None, 'ENTREGUE')


def test_leaving_the_tolerance_restarts_the_settle_clock():
    p = policy(settle_s=5.)
    p.behave()
    p.odom = odom_at(*p.target)
    assert p.behave()[1] == 'ASSENTANDO'
    p.odom = odom_at(p.target[0]+.5, p.target[1])
    assert p.behave()[1] == 'INDO_PARA_O_PERCURSO' and p.stable_since is None


def test_yaw_drift_is_corrected_towards_the_takeoff_heading():
    p = policy()
    p.behave()
    p.odom = odom_at(yaw=0.2)
    velocity, _ = p.behave()
    assert velocity[3] < 0


def test_a_stuck_transit_aborts_proposing_zero():
    p = policy(stage_timeout=0.01)
    p.behave()
    time.sleep(0.02)
    velocity, note = p.behave()
    assert note == 'ESTOURO_TRANSIT' and p.abort and velocity == (0., 0., 0., 0.)


def test_disabled_or_not_flying_stays_silent():
    p = policy()
    p.enabled = False
    assert p.step() == (None, 'HOLD')
    p.enabled = True
    assert p.step() == (None, 'HOLD'), 'sem /ap/status nao ha flight_ready'
