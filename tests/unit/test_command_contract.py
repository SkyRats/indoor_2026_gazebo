"""Contrato da proposta de comando: o que entra na cadeia e o que e recusado."""
import json

import pytest

from imav_autonomy.vehicle.contracts import PRIORITIES, decode, select

NOW = 100.0
MAX_TTL = 0.3


def proposal(source='navigation', stamp=NOW, ttl=0.2, velocity=None, **overrides):
    body = {'source': source, 'stamp': stamp, 'ttl': ttl,
            'priority': PRIORITIES[source], 'frame': 'base_link',
            'mode': 'velocity', 'velocity': velocity or [0.1, 0.0, 0.0, 0.0]}
    body.update(overrides)
    return json.dumps(body)


def test_valid_proposal_round_trips():
    decoded = decode(proposal(), 'navigation', NOW, MAX_TTL)
    assert decoded['velocity'] == [0.1, 0.0, 0.0, 0.0]


def test_expired_proposal_is_rejected():
    with pytest.raises(ValueError):
        decode(proposal(stamp=NOW - 0.5, ttl=0.2), 'navigation', NOW, MAX_TTL)


def test_future_proposal_is_rejected():
    """Carimbo no futuro seria uma forma de renovar comando indefinidamente."""
    with pytest.raises(ValueError):
        decode(proposal(stamp=NOW + 1.0), 'navigation', NOW, MAX_TTL)


def test_ttl_above_ceiling_is_rejected():
    with pytest.raises(ValueError):
        decode(proposal(ttl=MAX_TTL + 0.1), 'navigation', NOW, MAX_TTL)


def test_source_cannot_claim_another_priority():
    raw = proposal(source='navigation', priority=PRIORITIES['emergency'])
    with pytest.raises(ValueError):
        decode(raw, 'navigation', NOW, MAX_TTL)


def test_source_must_match_the_topic_it_arrived_on():
    with pytest.raises(ValueError):
        decode(proposal(source='navigation'), 'emergency', NOW, MAX_TTL)


def test_unknown_field_is_rejected():
    raw = json.loads(proposal())
    raw['gain'] = 1.0
    with pytest.raises(ValueError):
        decode(json.dumps(raw), 'navigation', NOW, MAX_TTL)


def test_duplicate_key_is_rejected():
    raw = '{"source": "navigation", "source": "emergency"}'
    with pytest.raises(ValueError):
        decode(raw, 'navigation', NOW, MAX_TTL)


@pytest.mark.parametrize('velocity', [
    [float('nan'), 0.0, 0.0, 0.0],
    [float('inf'), 0.0, 0.0, 0.0],
    [0.1, 0.0, 0.0],
])
def test_non_finite_or_short_velocity_is_rejected(velocity):
    with pytest.raises(ValueError):
        decode(proposal(velocity=velocity), 'navigation', NOW, MAX_TTL)


def test_priority_order_is_emergency_first():
    assert (PRIORITIES['emergency'] > PRIORITIES['recovery'] > PRIORITIES['precision']
            > PRIORITIES['navigation'] > PRIORITIES['legacy'])


def test_selection_takes_the_highest_priority():
    chosen = select({'navigation': proposal('navigation'),
                     'emergency': proposal('emergency')}, NOW, MAX_TTL)
    assert chosen['source'] == 'emergency'


def test_selection_ignores_malformed_without_dropping_the_rest():
    chosen = select({'emergency': '{nao e json', 'navigation': proposal('navigation')},
                    NOW, MAX_TTL)
    assert chosen['source'] == 'navigation'


def test_selection_returns_none_when_everything_expired():
    assert select({'navigation': proposal(stamp=NOW - 9)}, NOW, MAX_TTL) is None
