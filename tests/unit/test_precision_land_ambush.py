"""Pouso por emboscada na plataforma movel (ADR 0026): o veiculo espera PARADO
e o prato e que vem. Simulacao fechada, sem ROS: prato em onda triangular,
veiculo que obedece a velocidade proposta, camera e rangefinder ideais."""
import math
import time
from types import SimpleNamespace as NS

import pytest

from conftest import CONFIG
from imav_autonomy.mission.precision_land_policy import (
    PrecisionLandPolicy, bounce, descent_time)
from imav_bringup import profiles

SETTINGS = dict(profiles.load('sim_m3_circuit_platform_ambush', CONFIG)['precision_land'])
CENTRE, HALF, SPEED, PERIOD = (0., -4.5), 0.5, 0.1, 8.0
CAMERA_ABOVE_RANGEFINDER = 0.06


class World:
    def __init__(self, pitch_deg=0., start=1000., plate_phase=0., descent_lag=1.0):
        self.t, self.pitch_deg, self.plate_phase = start, pitch_deg, plate_phase
        self.x, self.y, self.above = 0.05, -4.45, 1.30        # `above`: rangefinder ate o prato
        self.vz, self.lag = 0., descent_lag
        p = PrecisionLandPolicy(SETTINGS, 'platform', 'ambush')
        p.now = lambda: self.t
        p.enabled, p.origin = True, (0., 0., 0.)
        p.target, p.nominal, p.stage = (CENTRE[0], CENTRE[1], 1), CENTRE, 'centre'
        p.marker, p.streak = {'id': 1}, 3
        self.policy = p

    def plate(self, t=None):
        t = self.t if t is None else t
        return CENTRE[1]+bounce(SPEED*(t+self.plate_phase), HALF)

    def plate_speed(self):
        return (self.plate(self.t+.01)-self.plate(self.t-.01))/.02

    def tilt_deg(self, t=None):
        return self.pitch_deg*math.sin(2*math.pi*(self.t if t is None else t)/PERIOD)

    def step(self, dt=0.05):
        p = self.policy
        p.odom = NS(pose=NS(pose=NS(position=NS(x=self.x, y=self.y, z=2.),
                                    orientation=NS(x=0., y=0., z=0., w=1.))))
        offset = self.plate()-self.y
        under = abs(offset) <= 0.40
        p.height, p.height_at = (self.above if under else self.above+0.66), time.monotonic()
        camera = self.above+CAMERA_ABOVE_RANGEFINDER
        if abs(offset)+0.34 <= camera:                          # marcador inteiro no quadro de 90 graus
            p.marker_stamp = self.t
            p.marker_odom, p.marker_height = (CENTRE[0], self.plate()), camera*1.18
            p.marker_velocity = (0., math.copysign(SPEED, self.plate_speed()))
            p.tilt.add(self.t, (math.sin(math.radians(self.tilt_deg())), 0.))
        velocity, note = p.behave()
        self.x += velocity[0]*dt
        self.y += velocity[1]*dt
        self.vz += (velocity[2]-self.vz)*min(1., dt/self.lag*3)  # o autopiloto nao obedece na hora
        self.above += self.vz*dt
        self.t += dt
        return velocity, note

    def fly(self, seconds=90.):
        notes, end = [], self.t+seconds
        while self.t < end and self.policy.stage != 'done':
            _, note = self.step()
            if not notes or notes[-1] != note:
                notes.append(note)
        return notes


def test_the_descent_time_matches_the_ramp():
    assert descent_time(0.33, 0.33, 0.3) == 0.0
    assert descent_time(0.80, 0.33, 0.3) == pytest.approx(0.2/0.3+1.64, abs=0.2)


@pytest.mark.parametrize('plate_phase', (0., 3., 7., 12., 16.))
def test_it_waits_still_and_is_under_the_plate_centre_at_touchdown(plate_phase):
    world = World(plate_phase=plate_phase)
    notes = world.fly()
    assert world.policy.stage == 'done', notes
    assert 'DESCENDO_PARADO' in notes and 'MEDINDO_PITCH_DO_PRATO' in notes
    touch = world.t+SETTINGS['touchdown_lead_s']
    assert world.plate(touch)-world.y == pytest.approx(0., abs=0.06)
    assert world.above <= SETTINGS['land_height']+0.02
    assert abs(world.y-CENTRE[1]) < 0.10, 'ficou no meio do curso: nao perseguiu o prato'


@pytest.mark.parametrize('plate_phase', (0., 4., 9., 13.))
def test_over_a_pitching_plate_it_waits_where_the_plate_will_be_level(plate_phase):
    world = World(pitch_deg=15., plate_phase=plate_phase)
    notes = world.fly(150.)
    assert world.policy.stage == 'done', notes
    touch = world.t+SETTINGS['touchdown_lead_s']
    assert world.plate(touch)-world.y == pytest.approx(0., abs=0.08)
    assert abs(world.tilt_deg(touch)) < 4.0
    assert abs(world.y-CENTRE[1]) <= HALF-0.15, 'longe das pontas do curso'


def test_if_the_plate_is_not_underneath_no_touchdown_is_handed_over():
    """Previsao errada: o rangefinder ve o piso. Nao se corta motor no escuro."""
    world = World()
    while world.policy.stage != 'descend':
        world.step()
    world.plate_phase += 8.0                                   # o prato "some" de baixo
    notes = []
    for _ in range(100):
        notes.append(world.step()[1])
        if world.policy.stage != 'descend':
            break
    assert 'PASSAGEM_PERDIDA' in notes and world.policy.stage == 'centre'


def test_an_unknown_strategy_is_refused():
    with pytest.raises(ValueError):
        PrecisionLandPolicy(SETTINGS, 'platform', 'chase')
