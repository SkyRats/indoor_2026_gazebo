"""Version 1 command proposal carried in std_msgs/String as strict JSON."""
import json
import math

PRIORITIES = {'emergency': 100, 'recovery': 80, 'precision': 60,
              'navigation': 40, 'legacy': 20}
FIELDS = {'source', 'stamp', 'ttl', 'priority', 'frame', 'mode', 'velocity'}


def decode(data, source, now, max_ttl):
    def unique(pairs):
        result = {}
        for k, v in pairs:
            if k in result:
                raise ValueError('duplicate key')
            result[k] = v
        return result
    p = json.loads(data, object_pairs_hook=unique)
    if not isinstance(p, dict) or set(p) != FIELDS:
        raise ValueError('unknown or missing field')
    if p['source'] != source or source not in PRIORITIES:
        raise ValueError('source mismatch')
    if type(p['priority']) is not int or p['priority'] != PRIORITIES[source]:
        raise ValueError('priority mismatch')
    if p['frame'] != 'base_link' or p['mode'] != 'velocity':
        raise ValueError('unsupported frame/mode')
    if not isinstance(p['velocity'], list) or len(p['velocity']) != 4:
        raise ValueError('velocity must be vx, vy, vz, yaw_rate')
    values = [p['stamp'], p['ttl']] + p['velocity']
    if not all(type(v) in (int, float) and math.isfinite(v) for v in values):
        raise ValueError('invalid numeric value')
    if not 0 < p['ttl'] <= max_ttl or not 0 <= now - p['stamp'] < p['ttl']:
        raise ValueError('expired/future proposal')
    return p


def select(proposals, now, max_ttl):
    valid = []
    for source, raw in proposals.items():
        try:
            valid.append(decode(raw, source, now, max_ttl))
        except (ValueError, TypeError, KeyError):
            continue
    return max(valid, key=lambda p: (p['priority'], p['stamp']), default=None)
