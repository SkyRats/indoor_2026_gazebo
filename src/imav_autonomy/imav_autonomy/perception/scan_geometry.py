"""Panel direction from the 2D scan: the yaw a frontal camera cannot see.

Approaching a window head-on, the camera has no angular baseline for rotation
about the vertical axis. The quad stays a rectangle, the vanishing points run
to infinity, and a pixel of corner noise becomes degrees of yaw — measured at
16 deg with a single surviving IPPE candidate, which is observability and not
ambiguity.

The 2D LiDAR measures range along a long line across that same wall, and the
yaw of a wall is exactly what a long line determines well. Measured on the
arena panel at 1.7 m: **0.14 deg** against 16 deg from IPPE on the same frame,
with 10.6 mm of residual over 69 returns. The precision follows from the
geometry rather than from a clean simulator — noise over baseline over root n
is 0.010 / 0.8 / sqrt(69), which is 0.09 deg.

What a single scan plane cannot give is vertical: nothing about the height of
the opening, and nothing about the panel tilting out of vertical. Those stay
with the camera and with the assumption that the panel is built plumb.

Since ADR 0020 the scan is no longer a LiDAR: it is the horizontal band of
the stereo depth (depth_scan.py). The line fit is the same; what changed is
that its noise is the stereo's, and that it is no longer independent of the
vision plane it is checked against. The 0.14 deg figure above is the LiDAR's
and has not been re-measured with the stereo band.
"""
import math

import numpy as np


def scan_points(scan, minimum, maximum):
    """Valid returns as Nx3 in the scan frame, whose plane is z = 0."""
    ranges = np.asarray(scan.ranges, dtype=np.float64)
    angles = scan.angle_min+np.arange(len(ranges))*scan.angle_increment
    # Eco igual ao minimo do sensor e retorno invalido (a propria fuselagem
    # no Gazebo em movimento), nao um eco a `range_min`; ver safety/corridor.py.
    keep = (np.isfinite(ranges) & (ranges >= minimum)
            & (ranges.astype(np.float32) > np.float32(scan.range_min))
            & (ranges <= min(maximum, scan.range_max)))
    ranges, angles = ranges[keep], angles[keep]
    return np.column_stack((ranges*np.cos(angles), ranges*np.sin(angles),
                            np.zeros(len(ranges))))


def line_fit(points, tolerance, iterations=40):
    """Dominant line through points, by RANSAC. Fixed seed, so reproducible.

    A scan across a window wall is not one line: it holds the panel, whatever
    is visible through the opening, and whatever stands beside the panel.
    Least squares would average all of it into a direction belonging to none.
    """
    if len(points) < 2:
        return None
    rng = np.random.default_rng(0)
    best = (0, None, None)
    for _ in range(iterations):
        first, second = points[rng.choice(len(points), 2, replace=False)]
        direction = second-first
        length = np.linalg.norm(direction)
        if length < 1e-6:
            continue
        direction = direction/length
        offset = (points-first)-np.outer((points-first) @ direction, direction)
        votes = int((np.linalg.norm(offset, axis=1) <= tolerance).sum())
        if votes > best[0]:
            best = (votes, direction, first)
    if best[1] is None:
        return None
    offset = (points-best[2])-np.outer((points-best[2]) @ best[1], best[1])
    inliers = points[np.linalg.norm(offset, axis=1) <= tolerance]
    if len(inliers) < 2:
        return None
    centre = inliers.mean(axis=0)
    direction = np.linalg.svd(inliers-centre, full_matrices=False)[2][0]
    spread = (inliers-centre)-np.outer((inliers-centre) @ direction, direction)
    return direction, centre, inliers, float(np.median(np.linalg.norm(spread, axis=1)))


def panel_direction(points, normal, centre, settings):
    """Direction of the panel where the scan plane cuts through it.

    The vision plane only decides which returns to look at. It is several
    degrees off, so that gate is deliberately loose and RANSAC does the
    rejecting — a tight gate here would throw away the ends of the wall,
    which are the returns that carry the angle.
    """
    near = points[np.abs((points-centre) @ normal) <= settings['scan_plane_tolerance']]
    if len(near) < settings['scan_min_points']:
        return None
    fitted = line_fit(near, settings['scan_line_tolerance'])
    if fitted is None:
        return None
    direction, line_centre, inliers, residual = fitted
    span = float(np.ptp(inliers @ direction))
    if len(inliers) < settings['scan_min_points'] or span < settings['scan_min_span']:
        return None
    # A reta tem de pertencer ao painel que a visao achou. Sem isto o RANSAC
    # prefere a parede do corredor, que e muito mais longa e corre na direcao
    # do olhar: medido, 15 m de extensao contra 1.5 m do painel real.
    off_plane = math.degrees(math.asin(min(1.0, abs(float(direction @ normal)))))
    if off_plane > settings['scan_max_disagreement_deg']:
        return None
    disagreement = float(abs(line_centre @ normal-centre @ normal))
    along = np.sort((inliers-centre) @ direction)
    left, right = along[along < 0], along[along > 0]
    gap = (float(right.min()-left.max()) if len(left) and len(right)
           and right.min()-left.max() > 2*settings['scan_line_tolerance'] else None)
    return {'direction': direction, 'centre': line_centre, 'off_plane_deg': off_plane,
            'points': int(len(inliers)), 'span_m': span, 'residual_m': residual,
            # Keep the legacy meaning of distance_m on /passages: agreement
            # between the RGB-D plane and the LiDAR line.  Consumers that need
            # panel range use the new optional field.
            'distance_m': disagreement,
            'panel_range_m': float(abs(line_centre @ normal)),
            'plane_disagreement_m': disagreement,
            # Optional evidence: scan height may miss the aperture entirely.
            'horizontal_gap_m': gap}
