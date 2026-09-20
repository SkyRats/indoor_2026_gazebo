"""Missao 2 (ADR 0027): entrar na sala escura, contar os bonecos e sair.
Simulacao fechada, sem ROS: veiculo que obedece a velocidade proposta, camera
inferior ideal de 90 graus e a sala da arena gerada."""
import math
import time
from types import SimpleNamespace as NS

import numpy as np
import pytest

from conftest import CONFIG
from imav_autonomy.mission.room_inspect_policy import BabyTracks, RoomInspectPolicy, STAGES
from imav_bringup import profiles

SETTINGS = dict(profiles.load('sim_m2_room', CONFIG)['room_inspect'])
FOCAL, SIZE = 320.0, (640, 480)
ROOM = (10.5, 13.0, -1.3, 1.2)
WINDOW = {'x': 10.5, 'y': 0.45, 'z': 1.5, 'half_w': 0.30, 'half_h': 0.25}


def quaternion(yaw):
    return NS(x=0., y=0., z=math.sin(yaw/2), w=math.cos(yaw/2))


#: Erro de rumo da odometria em relacao ao mundo. Foi o que o primeiro voo
#: mostrou (run 20260920T102924): 2 graus em 9 m sao 0,32 m ao lado do vao.
HEADING_ERROR = math.radians(2.0)
FOV = math.radians(100)


class World:
    """(x, y, z, yaw) e a VERDADE. A politica recebe a odometria: a posicao certa
    (GPS) e o RUMO com HEADING_ERROR de vies (bussola) — a arena "gira" em torno
    da decolagem para quem planeja por ele. A varredura sai da verdade."""

    def __init__(self, babies, start=(0., 0., 1.5, 0.), heading_error=HEADING_ERROR, inspect=False):
        self.t = 5000.
        self.x, self.y, self.z, self.yaw = start
        self.heading_error = heading_error
        self.traverse_works = True
        self.see_window = True
        self.drift = 0.0            # quanto a odometria derivou de lado, la dentro (m)
        self.requested = False
        self.traverse = {'stage': 'done', 'crossings': 2, 'abort': None}   # depois do percurso
        self.babies = babies
        self.path = []
        p = RoomInspectPolicy(dict(SETTINGS, inspect=1.0 if inspect else 0.0))
        p.now = lambda: self.t
        p.enabled = True
        p.ap = NS(armed=True, flying=True, mode=4, failsafe=False)
        self.policy = p

    def detections(self):
        """O que uma camera inferior de 90 graus ve, com o topo da imagem para a
        frente do corpo (mesma convencao de `ground_offset`)."""
        seen = []
        for bx, by in self.babies:
            ex, ey = bx-self.x, by-self.y
            ahead = ex*math.cos(self.yaw)+ey*math.sin(self.yaw)
            left = -ex*math.sin(self.yaw)+ey*math.cos(self.yaw)
            u = (SIZE[0]-1)/2-left*FOCAL/self.z
            v = (SIZE[1]-1)/2-ahead*FOCAL/self.z
            if 20 <= u <= SIZE[0]-20 and 20 <= v <= SIZE[1]-20:
                seen.append({'centre_px': [u, v]})
        return seen

    def fly_the_window(self, dt):
        """O `window_traverse` de mentira: alinha pelo que VE (a verdade), fica de
        frente, atravessa o vao em linha reta e entrega 0.9 m depois da parede."""
        if self.traverse['stage'] == 'done':
            return
        target_y, speed = WINDOW['y'], 0.25
        if abs(self.y-target_y) > 0.01 or abs(self.yaw) > 0.01:
            self.y += max(-speed*dt, min(speed*dt, target_y-self.y))
            self.yaw += max(-0.3*dt, min(0.3*dt, -self.yaw))
        elif self.x < WINDOW['x']+0.35:                     # onde o window_traverse real entrega
            self.x += speed*dt
        else:
            self.traverse = {'stage': 'done', 'crossings': self.traverse['crossings']+1, 'abort': None}

    def bright_view(self):
        """O vao azul visto de DENTRO pela camera frontal (a verdade, nao a odometria)."""
        if self.x <= WINDOW['x']+0.3 or math.cos(self.yaw) > -0.9:
            return None
        distance = self.x-WINDOW['x']
        left = -(WINDOW['y']-self.y)-SETTINGS['camera_left_m']     # de frente para -X, esquerda = -y
        u = (SIZE[0]-1)/2-left*FOCAL/distance
        width = 0.60*FOCAL/distance
        if u-width/2 < 1 or u+width/2 > SIZE[0]-2:
            return None
        return {'stamp': self.t, 'image_size': list(SIZE), 'focal_px': FOCAL,
                'openings': [{'centre_px': [u, 239.5], 'width_px': width, 'height_px': width/1.2}]}

    def step(self, dt=0.05):
        p = self.policy
        p.odom = NS(pose=NS(pose=NS(position=NS(x=self.x, y=self.y+self.drift, z=self.z),
                                    orientation=quaternion(self.yaw-self.heading_error))))
        p.ap_at = p.odom_at = p.height_at = time.monotonic()
        p.height = self.z
        if p.stage == 'enter' and self.traverse_works:
            if self.traverse['stage'] == 'done' and not self.requested:
                self.traverse = dict(self.traverse, stage='align')      # rearmado pelo pedido
            self.requested = True
            self.fly_the_window(dt)
        p.on_traverse(dict(self.traverse))
        bright = self.bright_view()
        if bright is not None and self.see_window:
            p.on_bright(bright)
        lit = p.light and ROOM[0] <= self.x <= ROOM[1]
        p.on_babies({'stamp': self.t, 'image_size': list(SIZE), 'focal_px': FOCAL,
                     'height_m': self.z, 'babies': self.detections() if lit else []})
        velocity, note = p.step()
        if velocity is not None:
            vx, vy, vz, wz = velocity
            self.x += (vx*math.cos(self.yaw)-vy*math.sin(self.yaw))*dt
            self.y += (vx*math.sin(self.yaw)+vy*math.cos(self.yaw))*dt
            self.z += vz*dt
            self.yaw += wz*dt
        self.path.append((self.x, self.y, self.z, self.yaw, p.stage, p.light))
        self.t += dt
        return note

    def fly(self, seconds=400., speedup=None):
        notes, end = [], self.t+seconds
        while self.t < end and self.policy.stage != 'done' and self.policy.abort is None:
            note = self.step()
            if not notes or notes[-1] != note:
                notes.append(note)
        return notes


@pytest.fixture(autouse=True)
def fast_clock(monkeypatch):
    """dwell/timeouts usam time.monotonic: anda junto com o relogio simulado."""
    clock = {'t': 1000.}
    monkeypatch.setattr(time, 'monotonic', lambda: clock['t'])
    original = World.step

    def step(self, dt=0.05):
        clock['t'] += dt
        return original(self, dt)
    monkeypatch.setattr(World, 'step', step)


BABIES = [(12.36, 0.91), (10.92, -0.83), (12.70, -0.64), (11.6, 0.2)]


def test_it_goes_in_turns_around_and_comes_out_without_wandering_in_the_dark():
    """Primeiro entrar e sair (equipe, 20/set/2026): la dentro o VIO nao tem o
    que rastrear, entao nada de passeio por odometria — gira no lugar e sai."""
    world = World(BABIES)
    notes = world.fly()
    p = world.policy
    assert p.stage == 'done' and p.abort is None, notes
    assert 'CONTANDO' not in notes and 'ALINHADO_PELA_JANELA' in notes
    inside = [s for s in world.path if s[0] > WINDOW['x']+0.2]
    assert max(s[0] for s in inside) < WINDOW['x']+SETTINGS['inside_m']+0.15, 'so o bastante para enquadrar o vao'
    assert world.x < WINDOW['x']-1.0 and not p.light


def test_the_way_out_follows_the_lit_window_not_the_odometry():
    """Run 20260920T112547: 47 s la dentro, 10 cm de deriva, 1 cm de folga na
    saida so por odometria. Aqui a odometria deriva 15 cm de lado e a saida
    continua pelo meio do vao, porque quem alinha e a janela acesa."""
    world = World(BABIES)
    while world.policy.stage != 'turn':
        world.step()
    world.drift = 0.15
    world.fly()
    assert world.policy.stage == 'done'
    out = [s for s in world.path if s[4] == 'exit' and abs(s[0]-WINDOW['x']) <= 0.2]
    assert out and max(abs(s[1]-WINDOW['y']) for s in out) < 0.06


def test_if_the_lit_window_is_never_seen_it_still_leaves_by_the_entry_line():
    world = World(BABIES)
    world.see_window = False
    notes = world.fly()
    assert world.policy.stage == 'done', notes
    assert 'SEM_VER_O_VAO_SAI_PELA_LINHA_DA_ENTRADA' in notes
    out = [s for s in world.path if s[4] == 'exit' and abs(s[0]-WINDOW['x']) <= 0.2]
    assert out and max(abs(s[1]-WINDOW['y']) for s in out) < 0.08


def test_with_inspection_on_it_counts_every_baby_once():
    world = World(BABIES, inspect=True)
    notes = world.fly()
    p = world.policy
    assert p.stage == 'done' and p.abort is None, notes
    assert p.completed == list(STAGES[1:-1])
    assert p.tracks.count() == len(BABIES)
    for bx, by in BABIES:                                  # 2 graus de rumo: ate ~4 cm a 1.2 m
        assert min(math.hypot(t[0]-bx, t[1]-by) for t in p.tracks.confirmed()) < 0.08
    assert world.x < WINDOW['x']-1.0 and not p.light, 'fora da sala, LEDs apagados'
    assert abs(math.atan2(math.sin(world.yaw-math.pi), math.cos(world.yaw-math.pi))) < 0.15, \
        'saiu de frente'


def test_the_wall_is_crossed_only_through_the_blue_opening_both_ways():
    world = World(BABIES)
    world.fly()
    crossing = [s for s in world.path if abs(s[0]-WINDOW['x']) <= 0.20]
    assert len(crossing) > 20
    body_half_w, below, above = 0.333/2, 0.226, 0.026      # caixa do imav_iris_small
    for x, y, z, *_ in crossing:
        assert abs(y-WINDOW['y'])+body_half_w < WINDOW['half_w']
        under = (z-below)-(WINDOW['z']-WINDOW['half_h'])
        over = (WINDOW['z']+WINDOW['half_h'])-(z+above)
        assert min(under, over) > 0.0
    # Quem centra o corpo no vao e o window_traverse; o que ESTE comportamento
    # garante e sair na mesma altura em que ele entrou.
    heights = {stage: [s[2] for s in crossing if s[4] == stage] for stage in ('enter', 'exit')}
    assert max(heights['exit'])-min(heights['enter']) < 0.03
    assert min(heights['exit'])-max(heights['enter']) > -0.03
    stages = {s[4] for s in crossing}
    assert stages == {'enter', 'exit'}


def test_the_leds_are_on_only_from_the_window_in_to_the_window_out():
    world = World(BABIES)
    world.fly()
    assert all(not s[5] for s in world.path if s[4] == 'approach')
    assert all(s[5] for s in world.path if s[4] in ('enter', 'survey', 'turn', 'realign', 'exit'))
    assert all(s[5] for s in world.path if ROOM[0] <= s[0] <= ROOM[1])


def test_inside_it_stays_clear_of_the_walls_and_under_the_ceiling():
    world = World(BABIES, inspect=True)
    world.fly()
    inside = [s for s in world.path if s[4] == 'survey']
    assert inside
    for x, y, z, *_ in inside:
        assert min(x-ROOM[0], ROOM[1]-x, y-ROOM[2], ROOM[3]-y) > 0.3   # comeca onde a travessia o deixou
        assert z < 2.0


def test_an_empty_room_counts_zero_and_still_comes_out():
    world = World([])
    world.fly()
    assert world.policy.stage == 'done' and world.policy.tracks.count() == 0


def test_a_baby_seen_from_four_viewpoints_is_still_one_baby():
    tracks = BabyTracks(SETTINGS['merge_m'], SETTINGS['confirm_frames'])
    for k in range(40):                                # 0.2 m de erro de projecao entre vistas
        tracks.add((11.0+0.2*math.cos(k), 0.3+0.2*math.sin(k)))
    assert tracks.count() == 1


def test_a_glimpse_is_not_a_baby():
    """Contar a MAIS zera a pontuacao; um reflexo visto duas vezes nao conta."""
    tracks = BabyTracks(SETTINGS['merge_m'], SETTINGS['confirm_frames'])
    for _ in range(int(SETTINGS['confirm_frames'])-1):
        tracks.add((12.0, -0.5))
    assert tracks.count() == 0
    tracks.add((12.0, -0.5))
    assert tracks.count() == 1


def test_detections_outside_the_survey_or_with_the_vehicle_tilted_are_ignored():
    world = World(BABIES)
    p = world.policy
    world.step()
    frame = {'stamp': world.t, 'image_size': list(SIZE), 'focal_px': FOCAL, 'height_m': 1.7,
             'babies': [{'centre_px': [320., 240.]}]}
    p.light = True
    p.on_babies(frame)
    assert p.frames == 0, 'fora do estagio survey'
    p.stage = 'survey'
    p.odom.pose.pose.orientation = NS(x=math.sin(math.radians(10)/2), y=0., z=0.,
                                      w=math.cos(math.radians(10)/2))
    p.on_babies(frame)
    assert p.frames == 0, 'veiculo inclinado 10 graus'
    p.odom.pose.pose.orientation = quaternion(0.)
    p.on_babies(dict(frame, stamp=world.t-5.0))
    assert p.frames == 0, 'quadro velho'
    p.on_babies(frame)
    assert p.frames == 1


def test_it_gives_up_instead_of_hanging_if_a_stage_never_ends():
    world = World(BABIES)
    world.policy.settings = dict(SETTINGS, stage_timeout=2.0)
    notes = world.fly(30.)
    assert world.policy.abort == 'ESTOURO_APPROACH' and not world.policy.light, notes


def test_odometry_only_brings_it_to_the_wall_and_the_window_is_flown_like_the_course_ones():
    """Run 20260920T102924: pela odometria chegou 0,3 m ao lado e raspou. Quem
    atravessa e o `window_traverse`; este comportamento cala e espera."""
    world = World(BABIES)
    while world.policy.stage in ('waiting', 'approach'):
        world.step()
    assert abs(world.y-WINDOW['y']) > 0.25, 'a odometria sozinha erra o vao'
    assert world.policy.stage == 'enter' and world.policy.light
    notes = set()
    while world.policy.stage == 'enter':
        velocity = world.policy.step()[0]
        assert velocity is None, 'calado: o veiculo e do window_traverse'
        notes.add(world.step())
    assert notes == {'ATRAVESSANDO_COMO_JANELA', 'DENTRO_DA_SALA'}
    gate = world.policy.gate
    assert abs(gate[1]-WINDOW['y']) < 0.05, 'a linha da sala e a da travessia, nao a da odometria'
    assert abs(gate[0]-WINDOW['x']) < 0.15


def test_it_waits_outside_if_nobody_flies_the_window():
    world = World(BABIES)
    world.traverse_works = False
    world.policy.settings = dict(SETTINGS, stage_timeout=40.0)
    notes = world.fly(200.)
    assert world.policy.abort == 'ESTOURO_ENTER' and not world.policy.light, notes
    assert world.x < WINDOW['x']-1.0, 'ficou do lado de fora'


def test_a_crossing_that_aborts_ends_the_mission_outside():
    world = World(BABIES)
    world.traverse_works = False
    while world.policy.stage != 'enter':
        world.step()
    world.step()
    world.traverse = {'stage': 'align', 'crossings': 2, 'abort': 'ESTOURO_ALIGN'}
    world.step()
    assert world.policy.abort == 'TRAVESSIA_ABORTOU' and not world.policy.light


def test_bright_bits_of_the_hall_seen_through_the_window_are_not_the_window():
    """Run 20260920T113415: retangulos claros pequenos, ao longe, viraram "janela
    a 4.7 m" e empurraram o veiculo de lado contra a borda do vao."""
    world = World(BABIES)
    while world.policy.stage != 'realign':
        world.step()
    p = world.policy
    p.bright, p.bright_at = None, -math.inf
    frame = {'stamp': world.t, 'image_size': list(SIZE), 'focal_px': FOCAL}
    p.on_bright(dict(frame, openings=[{'centre_px': [40., 240.], 'width_px': 41., 'height_px': 36.}]))
    assert p.bright is None, 'longe demais para ser o vao da sala'
    p.on_bright(dict(frame, openings=[{'centre_px': [320., 240.], 'width_px': 200., 'height_px': 60.}]))
    assert p.bright is None, 'proporcao errada'
    p.on_bright(dict(frame, openings=[{'centre_px': [40., 240.], 'width_px': 41., 'height_px': 36.},
                                      {'centre_px': [300., 240.], 'width_px': 192., 'height_px': 160.}]))
    assert p.bright is not None and abs(p.bright[1]-1.0) < 0.05
