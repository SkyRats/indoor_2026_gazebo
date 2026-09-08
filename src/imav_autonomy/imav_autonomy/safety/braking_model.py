"""Conservative stopping distance in metres; speed m/s, latency s, a m/s²."""
import math


def stopping_distance(speed, latency, deceleration, margin):
    if not all(math.isfinite(x) for x in (speed, latency, deceleration, margin)):
        raise ValueError('non-finite braking input')
    if speed < 0 or latency < 0 or deceleration <= 0 or margin < 0:
        raise ValueError('invalid braking limits')
    return speed * latency + speed * speed / (2 * deceleration) + margin


def clearance(opening, envelope, margin):
    if min(opening, envelope, margin) < 0:
        raise ValueError('negative geometry')
    return opening - envelope - 2 * margin
