"""Blue window geometry and tracking; no ROS or simulator truth."""
import math

import cv2
import numpy as np


def window_handover_complete(status):
    """True only after a committed traversal reports whole-body completion."""
    return (status.get('stage') == 'done'
            and bool(status.get('committed'))
            and 'traverse' in status.get('completed_stages', []))


def ordered_quad(points):
    points = np.asarray(points, dtype=np.float64).reshape(4, 2)
    center = points.mean(axis=0)
    points = points[np.argsort(np.arctan2(points[:, 1]-center[1], points[:, 0]-center[0]))]
    return np.roll(points, -np.argmin(points.sum(axis=1)), axis=0)


def plane_fit(points, tolerance, iterations=60, facing=None):
    """Dominant plane through 3D points, by RANSAC.

    Least squares is not enough here, even reweighted: the rim of a partial
    opening is contaminated by whatever is behind it — on mission 1, the bar
    crossing the window — and that contamination is a coherent surface of its
    own, not scattered noise. Reweighting converges onto a tilt between the
    two; RANSAC picks the surface with more support, which is the panel.

    The seed is fixed, so the same image always gives the same plane.

    `facing` demands the normal look back at the camera, as a cosine with the
    optical axis. Without it the dominant plane at range is the **floor**: the
    near mask merges panel, carpet and walls into one component, and the
    carpet has far more area. Measured on the dataset, the panel at 1.2 m
    gives |nz| = 1.00 and the floor at 2.0 m gives 0.01 — the separation is
    total. One flies through a hole in a wall, not through one in the floor.
    """
    rng = np.random.default_rng(0)
    sample = points if len(points) <= 600 else points[::max(1, len(points)//600)]
    best = (0, None, None)
    for _ in range(iterations):
        a, b, c = sample[rng.choice(len(sample), 3, replace=False)]
        normal = np.cross(b-a, c-a)
        length = np.linalg.norm(normal)
        if length < 1e-9:
            continue
        normal = normal/length
        if facing is not None and abs(normal[2]) < facing:
            continue
        votes = int((np.abs((sample-a) @ normal) <= tolerance).sum())
        if votes > best[0]:
            best = (votes, normal, a)
    if best[1] is None:
        if facing is not None:
            return None          # nenhum plano encarando a camera nesta nuvem
        centre = points.mean(axis=0)
        normal = np.linalg.svd(points-centre, full_matrices=False)[2][2]
        return normal, centre, float(np.median(np.abs((points-centre) @ normal)))
    inliers = points[np.abs((points-best[2]) @ best[1]) <= tolerance]
    if len(inliers) < 3:
        inliers = points
    centre = inliers.mean(axis=0)
    normal = np.linalg.svd(inliers-centre, full_matrices=False)[2][2]
    # Residuo sobre os inliers: mede a planaridade do suporte encontrado,
    # nao a mistura dele com o que estava atras.
    return normal, centre, float(np.median(np.abs((inliers-centre) @ normal)))


def back_project(mask, depth, camera_matrix):
    v, u = np.nonzero(mask)
    z = depth[v, u]
    return np.column_stack(((u-camera_matrix[0, 2])*z/camera_matrix[0, 0],
                            (v-camera_matrix[1, 2])*z/camera_matrix[1, 1], z))


def plane_depth(normal, centre, shape, camera_matrix):
    """Depth of a plane at every pixel, along that pixel's ray."""
    height, width = shape
    u = (np.arange(width)-camera_matrix[0, 2])/camera_matrix[0, 0]
    v = (np.arange(height)-camera_matrix[1, 2])/camera_matrix[1, 1]
    denominator = normal[0]*u[None, :]+normal[1]*v[:, None]+normal[2]
    with np.errstate(divide='ignore', invalid='ignore'):
        return np.where(np.abs(denominator) < 1e-6, np.inf,
                        float(normal @ centre)/denominator)


def quad_on_plane(quad, camera_matrix, normal, centre):
    """Intersect calibrated corner rays with a measured panel plane.

    This is deliberately independent from PnP and from the configured window
    dimensions.  It is therefore usable as evidence *about* metric width and
    height instead of feeding a known size to PnP and accepting the resulting
    scale as proof of that same size.
    """
    quad = ordered_quad(quad)
    rays = np.column_stack(((quad[:, 0]-camera_matrix[0, 2])/camera_matrix[0, 0],
                            (quad[:, 1]-camera_matrix[1, 2])/camera_matrix[1, 1],
                            np.ones(4)))
    denominator = rays @ np.asarray(normal, np.float64)
    if np.any(np.abs(denominator) < 1e-6):
        return None
    scale = float(np.asarray(normal) @ np.asarray(centre))/denominator
    corners = rays*scale[:, None]
    if np.any(~np.isfinite(corners)) or np.any(corners[:, 2] <= 0):
        return None
    sides = np.linalg.norm(corners-np.roll(corners, -1, axis=0), axis=1)
    return {
        'corners': corners,
        'width_m': float((sides[0]+sides[2])/2),
        'height_m': float((sides[1]+sides[3])/2),
        'side_lengths_m': sides,
    }


def metric_size_matches(measured, expected, tolerance):
    """Whether independently measured width and height match their class."""
    if measured is None or len(measured) != 2 or len(expected) != 2:
        return False
    return all(math.isfinite(float(value)) and target > 0
               and abs(float(value)-target) <= tolerance*target
               for value, target in zip(measured, expected))


def colour_hole_quads(mask, settings):
    """Return inner holes of a painted frame, not filled rectangles.

    Colour no longer searches the image: depth already said where the passage
    is, and this only recovers the edge precisely, because a pixel edge
    localises far better than a depth edge. The thresholds scale with
    resolution, so they come from the profile: 640x480 in the simulator,
    1280x720 on the ZED Mini.
    """
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    contours, hierarchy = cv2.findContours(mask, cv2.RETR_TREE, cv2.CHAIN_APPROX_SIMPLE)
    candidates = []
    if hierarchy is None:
        return mask, candidates
    for i, contour in enumerate(contours):
        if hierarchy[0, i, 3] < 0 or cv2.contourArea(contour) < settings['min_contour_area_px']:
            continue
        perimeter = cv2.arcLength(contour, True)
        quad = cv2.approxPolyDP(contour, 0.025*perimeter, True)
        if len(quad) != 4 or not cv2.isContourConvex(quad):
            continue
        quad = ordered_quad(quad)
        if np.min(np.linalg.norm(quad-np.roll(quad, 1, axis=0), axis=1)) < settings['min_quad_side_px']:
            continue
        candidates.append(quad)
    return mask, candidates


def estimate_window(quad, depth, camera_matrix, mask, settings, width, height,
                    plane=None, line=None):
    """IPPE with depth support on the colored border only.

    X right, Y down, Z through the opening. Pose is in the optical frame.
    The quad is the inner edge of the painted frame, so PnP takes the frame
    dimension, never the passable aperture behind it: confusing the two
    scales the pose along the ray by the width of the paint.
    Missing depth never implies a clear passage. Covariance is not invented.
    """
    object_points = np.array([[-width/2, -height/2, 0], [width/2, -height/2, 0],
                              [width/2, height/2, 0], [-width/2, height/2, 0]], np.float64)
    result = cv2.solvePnPGeneric(object_points, np.asarray(quad, np.float64),
                                 camera_matrix, np.zeros(5), flags=cv2.SOLVEPNP_IPPE)
    if not result[0]:
        return None
    border = np.zeros(depth.shape, np.uint8)
    # Band centred on the quad edge: it must cover the painted bar in pixels,
    # which shrinks with distance and grows with resolution.
    cv2.polylines(border, [quad.astype(np.int32)], True, 255, settings['border_band_px'])
    valid = ((border > 0) & (mask > 0) & np.isfinite(depth)
             & (depth >= settings['min_depth']) & (depth <= settings['max_depth']))
    v, u = np.nonzero(valid)
    # Bounded deterministic subsampling; enough spatial support, not a single pixel.
    step = max(1, len(u)//500)
    u, v = u[::step], v[::step]
    z = depth[v, u]
    rays = np.column_stack(((u-camera_matrix[0, 2])/camera_matrix[0, 0],
                            (v-camera_matrix[1, 2])/camera_matrix[1, 1], np.ones(len(u))))
    # Plano medido na propria moldura. IPPE devolve duas poses espelhadas e,
    # de frente, as duas reprojetam quase igual e tem residuo mediano quase
    # igual, porque o erro de inclinacao e antissimetrico e a mediana o
    # cancela. A normal do plano nao cancela, e e ela que desempata.
    depth_normal = (plane_fit(rays*z[:, None], settings['depth_tolerance'])[0]
                    if len(u) >= 12 else None)
    def score(center, rotation, corners, source, extra=None, check_reprojection=True):
        if np.any(corners[:, 2] <= 0) or not settings['min_depth'] <= center[2] <= settings['max_depth']:
            return None
        normal = rotation[:, 2]
        if normal @ center <= 0:
            return None
        rvec = cv2.Rodrigues(rotation)[0]
        projected = cv2.projectPoints(object_points, rvec, center, camera_matrix,
                                      np.zeros(5))[0].reshape(-1, 2)
        error = float(np.sqrt(np.mean(np.sum((projected-quad)**2, axis=1))))
        if check_reprojection and error > settings['max_reprojection_error']:
            return None
        tilt = (None if depth_normal is None else
                float(np.degrees(np.arccos(np.clip(abs(normal @ depth_normal), 0, 1)))))
        residual = np.abs((rays*z[:, None]-center) @ normal)
        support = int((residual <= settings['depth_tolerance']).sum())
        ratio = support/len(u) if len(u) else 0.0
        solution = {'center': center, 'rotation': rotation, 'corners': corners,
                    'reprojection_error_px': error, 'depth_samples': len(u),
                    'depth_support': support, 'depth_support_ratio': ratio,
                    'depth_residual_m': float(np.median(residual)) if len(u) else None,
                    'depth_normal_tilt_deg': tilt, 'pose_source': source,
                    'state': 'DEPTH_VERIFIED' if support >= 12 and ratio >= .6 else 'POSE_ONLY'}
        solution.update(extra or {})
        return solution

    # Orientacao do plano do painel quando ele existe: de frente, o quadrilatero
    # nao carrega a inclinacao, e o painel em volta carrega.
    solutions = []
    for rvec, tvec in zip(result[1], result[2]):
        scored = score(tvec.reshape(3), cv2.Rodrigues(rvec)[0],
                       object_points @ cv2.Rodrigues(rvec)[0].T + tvec.reshape(3), 'ippe')
        if scored is not None:
            solutions.append(scored)
    if not solutions:
        return None
    solutions.sort(key=lambda s: (s['state'] != 'DEPTH_VERIFIED',
                                  s['depth_normal_tilt_deg'] if s['depth_normal_tilt_deg'] is not None else 0,
                                  s['depth_residual_m'] if s['depth_samples'] >= 12 else 0,
                                  s['reprojection_error_px']))
    best = solutions[0]
    best['pose_candidates'] = len(solutions)
    # Cada estimador entrega o que ele observa bem. O tamanho aparente do
    # quadrilatero fixa a distancia, e isso o PnP mede bem mesmo de frente:
    # 13.5 mm medidos. A inclinacao ele nao mede de frente, e o painel em
    # volta mede: 16 graus contra 4.6. Entao a posicao vem de um e a
    # orientacao do outro, em vez de aceitar o pior de cada um.
    rotation, source, extra = None, None, {}
    if line is not None and plane is not None:
        rotation = orientation_from_line(line, plane[0], best['center'])
        source = 'scan_panel'
    if rotation is None and plane is not None:
        anchored = pose_on_plane(quad, camera_matrix, plane[0], plane[1], width, height)
        # Portao pela forma, nao pela reprojecao: reprojecao e cega a
        # inclinacao de frente, que e exatamente o que o IPPE minimiza
        # enquanto erra a normal.
        if anchored is not None and anchored['aspect_error'] <= settings['max_aspect_error']:
            if anchored['rotation'][:, 2] @ best['center'] > 0:
                rotation, source = anchored['rotation'], 'panel_plane_orientation'
                extra = {k: anchored[k] for k in ('plane_scale', 'aspect_error')}
    if rotation is not None:
        best.update(rotation=rotation, pose_source=source,
                    corners=object_points @ rotation.T + best['center'], **extra)
    return best


def pose_on_plane(quad, camera_matrix, normal, centre, width, height):
    """Pose of the quad anchored on a plane measured elsewhere in the image.

    Head-on, IPPE cannot see the tilt: the quad is nearly a rectangle, the
    vanishing points run off to infinity, and a pixel of corner noise becomes
    degrees of normal. Measured: 16 deg at 1.6 m from a single surviving
    candidate, so it is observability and not the planar ambiguity.

    The panel around the window does not have that problem. It is thousands
    of pixels over a wide area and its RANSAC normal comes out at 1 to 4 deg,
    so orientation comes from there. The corners are then rays crossing that
    plane, and the known dimension only sets the scale along the ray, which
    is the one thing a frontal view does measure well.
    """
    rays = np.column_stack(((quad[:, 0]-camera_matrix[0, 2])/camera_matrix[0, 0],
                            (quad[:, 1]-camera_matrix[1, 2])/camera_matrix[1, 1],
                            np.ones(len(quad))))
    denominator = rays @ normal
    if np.any(np.abs(denominator) < 1e-6):
        return None
    corners = rays*((normal @ centre)/denominator)[:, None]
    if np.any(corners[:, 2] <= 0):
        return None
    sides = np.linalg.norm(corners-np.roll(corners, -1, axis=0), axis=1)
    measured = ((sides[0]+sides[2])/2, (sides[1]+sides[3])/2)
    if min(measured) < 1e-3:
        return None
    # Escala ao longo do raio: mantem os cantos sobre os proprios raios e
    # leva o plano para a distancia que a dimensao conhecida exige.
    scale = float(np.mean((width/measured[0], height/measured[1])))
    corners = corners*scale
    z_axis = normal if normal @ corners.mean(axis=0) > 0 else -normal
    x_axis = corners[1]-corners[0]
    x_axis = x_axis-(x_axis @ z_axis)*z_axis
    length = np.linalg.norm(x_axis)
    if length < 1e-9:
        return None
    x_axis = x_axis/length
    rotation = np.column_stack((x_axis, np.cross(z_axis, x_axis), z_axis))
    return {'center': corners.mean(axis=0), 'rotation': rotation, 'corners': corners,
            'plane_scale': scale, 'measured_edge_m': measured,
            'aspect_error': float(abs(measured[0]/measured[1]/(width/height)-1))}


def orientation_from_line(direction, reference_normal, center):
    """Window frame from the panel's scan line and the vision plane.

    The panel plane contains the line the scan cuts across it, so the normal
    can only be perpendicular to that line. Removing from the vision normal
    its component along the line leaves exactly the rotation the camera does
    observe, while the LiDAR supplies the one it does not.

    An earlier version built this from gravity instead, and gravity here can
    only come from the VIO — which made the orientation fail whenever
    odometry did, and it did. The vision normal is already in hand, already
    in the right frame, and needs no external reference.

    X along the panel, Y down, Z out through the opening.
    """
    direction = np.asarray(direction, dtype=np.float64)
    length = np.linalg.norm(direction)
    if length < 1e-9:
        return None
    direction = direction/length
    normal = np.asarray(reference_normal, dtype=np.float64)
    normal = normal-(normal @ direction)*direction
    length = np.linalg.norm(normal)
    if length < 1e-6:        # visao e LiDAR discordam em 90 graus: nada a extrair
        return None
    z_axis = normal/length
    if z_axis @ center < 0:
        z_axis = -z_axis
    x_axis = direction
    y_axis = np.cross(z_axis, x_axis)
    if y_axis[1] < 0:        # Y do frame da janela aponta para baixo na imagem
        x_axis, y_axis = -x_axis, -y_axis
    return np.column_stack((x_axis, y_axis, z_axis))


def transform_matrix(translation, quaternion):
    q = np.asarray(quaternion, dtype=np.float64)
    norm = np.linalg.norm(q)
    if not np.isfinite(norm) or norm < 0.9:
        raise ValueError('invalid transform quaternion')
    x, y, z, w = q/norm
    rotation = np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                         [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                         [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
    return rotation, np.asarray(translation, np.float64)


class PassageTracker:
    """Associate fixed landmarks in odom; expiry uses original sensor stamps."""
    def __init__(self):
        self.tracks = {}
        self.next_id = 0

    def update(self, observations, stamp):
        self.tracks = {k: v for k, v in self.tracks.items() if 0 <= stamp-v['stamp'] < 1.0}
        available = set(self.tracks)
        for observation in observations:
            candidates = [(np.linalg.norm(observation['center']-self.tracks[k]['center']), k)
                          for k in available]
            distance, key = min(candidates, default=(float('inf'), -1))
            if distance > 0.3:
                key = self.next_id
                self.next_id += 1
                hits = 1
            else:
                available.remove(key)
                hits = self.tracks[key]['hits']+1
            # Publish the measured pose; association must not conceal a bad fit.
            observation.update(id=key, observations=hits, stamp=stamp)
            self.tracks[key] = {'center': observation['center'], 'stamp': stamp, 'hits': hits}
        return observations


EDGE_NAMES = ('top', 'right', 'bottom', 'left')


def _copy_observation(observation):
    """Copy the small geometry record without copying image-sized arrays."""
    copied = dict(observation)
    for key in ('center', 'center_camera', 'normal', 'normal_camera', 'corners',
                'rotation'):
        if key in copied and copied[key] is not None:
            copied[key] = np.asarray(copied[key], np.float64).copy()
    copied['panel_side_support'] = dict(copied.get('panel_side_support', {}))
    copied['scan'] = (None if copied.get('scan') is None
                       else dict(copied['scan']))
    return copied


class WindowTargetTracker:
    """Two-phase window state machine: geometric lock, then local frame track.

    The saved landmark is immutable in odom.  Frame measurements correct the
    current bearing in camera coordinates; they never republish odometry
    prediction as a new visual measurement and never move the landmark freely.
    """
    SEARCH_PANEL = 'SEARCH_PANEL'
    ACQUIRING = 'ACQUIRING'
    GEOMETRY_LOCKED = 'GEOMETRY_LOCKED'
    FRAME_TRACKED = 'FRAME_TRACKED'
    ODOM_COAST = 'ODOM_COAST'
    LOST = 'LOST'

    def __init__(self, settings):
        self.settings = settings
        # A cor da abertura desta travessia. A azul (600 x 500) vale 0,5 pt e
        # a vermelha (400 x 400) vale 1 pt no V4; qual delas e um dado do
        # perfil, nao do tracker. Depois de `release` vale
        # `window_colour_after_release` (a janela 2 do circuito e a vermelha).
        self.wanted = str(settings.get('window_colour', 'blue'))
        self.state = self.SEARCH_PANEL
        self.candidate = None
        self.candidate_since = None
        self.candidate_hits = 0
        self.target = None
        self.target_id = None
        self.next_id = 0
        self.geometry_stamp = None
        self.visual_stamp = None
        self.measurement_stamp = None
        self.last_rejection = None
        self.candidates = 0
        self.visible_edges = []
        self.projected_roi = None
        self.projected_corners = None
        self.center_camera = None
        self.observed_components = []
        # Tracking expiry is derived from the existing input-age budget.  Six
        # perception periods at the configured limit equals the old 1.5 s
        # coast budget for the base profile, so this does not add another knob.
        self.track_timeout = 6.0*float(settings['max_age'])

    @property
    def locked(self):
        return self.target is not None

    def release(self, colour=None, dark_interior=False):
        """Volta a procurar: a janela seguinte e outro alvo, com outro id.

        O lock protege uma travessia contra troca de alvo no meio; nao e um
        voto de que so existe uma janela. O bastao do desvio dos tubos e o
        unico que chama isto (ver `rgbd_nodes.on_tubes_status`), e chama uma
        vez: o `next_id` sobrevive para que o id novo nunca colida com o
        antigo que o comportamento ainda pode ter em memoria.
        """
        next_id, timeout = self.next_id, self.track_timeout
        self.__init__(self.settings)
        self.next_id, self.track_timeout = next_id, timeout
        self.wanted = str(colour or self.settings.get('window_colour_after_release', self.wanted))
        # So a travessia da sala escura aceita vao sem fundo medido (ver `openings`).
        self.dark_interior = bool(dark_interior)
        self.last_rejection = 'released_for_next_window'

    def _valid_geometry(self, observation):
        sides = observation.get('panel_side_support', {})
        measured = (observation.get('measured_width_m'),
                    observation.get('measured_height_m'))
        expected = (observation.get('aperture_width_m'),
                    observation.get('aperture_height_m'))
        lidar = observation.get('scan')
        try:
            camera = np.asarray(observation.get('center_camera', []), np.float64)
            in_mission_corridor = (camera.shape == (3,)
                                   and abs(float(camera[0]))
                                   <= float(expected[0]))
            lidar_range_valid = (lidar is not None and math.isfinite(
                float(lidar.get('panel_range_m', math.nan))))
        except (TypeError, ValueError):
            return False
        checks = (
            self.wanted == 'any' or observation.get('class') == self.wanted,
            observation.get('state') == 'DEPTH_VERIFIED',
            observation.get('background_depth_state') in (
                ('MEASURED_BACKGROUND', 'DARK_INTERIOR') if getattr(self, 'dark_interior', False)
                else ('MEASURED_BACKGROUND',)),
            len(sides) == 4 and min(sides.values(), default=0.0)
            >= self.settings['window_side_support_min'],
            metric_size_matches(measured, expected,
                                self.settings['window_size_tolerance']),
            observation.get('panel_confirmed') is True,
            lidar_range_valid,
            in_mission_corridor,
        )
        return all(checks)

    @staticmethod
    def _panel_range(observation):
        lidar = observation.get('scan') or {}
        return float(lidar.get('panel_range_m', math.inf))

    def select_front_panel(self, observations):
        """Pick the opening on the nearest LiDAR-confirmed frontal panel.

        Colour support remains a validity gate, not the ranking objective.
        A stronger blue object behind the acquired panel therefore cannot win.
        """
        valid = [o for o in observations if self._valid_geometry(o)]
        if not valid:
            return None
        return min(valid, key=lambda o: (
            self._panel_range(o),
            abs(float(np.asarray(o['center_camera'])[0])),
            float(np.linalg.norm(np.asarray(o['center_camera'])))))

    def _consistent(self, observation):
        previous = self.candidate
        if previous is None or observation.get('class') != previous.get('class'):
            return False
        expected = min(float(observation['aperture_width_m']),
                       float(observation['aperture_height_m']))
        if np.linalg.norm(np.asarray(observation['center'])-previous['center']) > .5*expected:
            return False
        for key in ('measured_width_m', 'measured_height_m'):
            reference = max(1e-6, float(previous[key]))
            if abs(float(observation[key])-reference) > self.settings['window_size_tolerance']*reference:
                return False
        a = np.asarray(observation['normal'], np.float64)
        b = np.asarray(previous['normal'], np.float64)
        cosine = abs(float(a @ b)/(max(1e-9, np.linalg.norm(a)*np.linalg.norm(b))))
        angle = math.degrees(math.acos(np.clip(cosine, 0.0, 1.0)))
        if angle > min(20.0, float(self.settings['scan_max_disagreement_deg'])):
            return False
        return abs(self._panel_range(observation)-self._panel_range(previous)) <= .5*expected

    def update_geometry(self, observations, stamp):
        """Consume raw geometric observations without ever switching a lock."""
        stamp = float(stamp)
        self.candidates = len(observations)
        if self.locked:
            self.last_rejection = 'global_acquisition_disabled_after_lock'
            return self.snapshot(stamp, 'ODOMETRY')
        chosen = self.select_front_panel(observations)
        if chosen is None:
            if self.state == self.ACQUIRING:
                self.last_rejection = 'acquisition_observation_missing'
            else:
                self.last_rejection = 'no_front_panel_candidate'
            self.candidate = None
            self.candidate_since = None
            self.candidate_hits = 0
            self.state = self.SEARCH_PANEL
            return self.snapshot(stamp, 'NONE')
        chosen = _copy_observation(chosen)
        if not self._consistent(chosen):
            self.candidate = chosen
            self.candidate_since = stamp
            self.candidate_hits = 1
            self.state = self.ACQUIRING
            self.last_rejection = None
            return self.snapshot(stamp, 'GEOMETRY')
        self.candidate = chosen
        self.candidate_hits += 1
        if (self.candidate_hits < 2 or stamp-self.candidate_since
                < self.settings['window_confirmation_time']):
            self.state = self.ACQUIRING
            return self.snapshot(stamp, 'GEOMETRY')
        self.target = chosen
        self.target_id = int(chosen.get('id', self.next_id))
        self.next_id = max(self.next_id, self.target_id+1)
        self.geometry_stamp = stamp
        self.measurement_stamp = stamp
        self.center_camera = np.asarray(chosen['center_camera'], np.float64).copy()
        self.state = self.GEOMETRY_LOCKED
        self.visible_edges = list(EDGE_NAMES)
        self.observed_components = ['lateral', 'vertical']
        return self.snapshot(stamp, 'GEOMETRY')

    @staticmethod
    def _camera_points(points_odom, odom_from_camera):
        rotation, translation = odom_from_camera
        return (np.asarray(points_odom)-np.asarray(translation)) @ np.asarray(rotation)

    def project(self, odom_from_camera, camera_matrix, image_shape):
        if not self.locked:
            return None
        corners = self._camera_points(self.target['corners'], odom_from_camera)
        center = self._camera_points(np.asarray(self.target['center'])[None, :],
                                     odom_from_camera)[0]
        if center[2] <= .03 or np.count_nonzero(corners[:, 2] > .03) < 2:
            self.projected_roi = None
            self.projected_corners = None
            self.center_camera = center
            return None
        pixels = np.column_stack((
            camera_matrix[0, 0]*corners[:, 0]/corners[:, 2]+camera_matrix[0, 2],
            camera_matrix[1, 1]*corners[:, 1]/corners[:, 2]+camera_matrix[1, 2]))
        height, width = image_shape[:2]
        low, high = pixels.min(axis=0), pixels.max(axis=0)
        margin = np.maximum(8.0, .25*(high-low))
        x0, y0 = np.floor(low-margin).astype(int)
        x1, y1 = np.ceil(high+margin).astype(int)
        roi = [max(0, x0), max(0, y0), min(width-1, x1), min(height-1, y1)]
        if roi[2] <= roi[0] or roi[3] <= roi[1]:
            self.projected_roi = None
            self.projected_corners = pixels
            self.center_camera = center
            return None
        self.projected_roi = [int(v) for v in roi]
        self.projected_corners = pixels
        self.center_camera = center
        return pixels, self.projected_roi

    @staticmethod
    def _fit_expected_edge(points, start, end):
        vector = end-start
        length = float(np.linalg.norm(vector))
        if length < 4.0:
            return None
        along = vector/length
        normal = np.array([-along[1], along[0]])
        relative = points-start
        coordinate = relative @ along
        distance = np.abs(relative @ normal)
        band = max(4.0, .08*length)
        selected = points[(coordinate >= -.08*length) & (coordinate <= 1.08*length)
                          & (distance <= band)]
        if len(selected) < max(8, int(.12*length)):
            return None
        vx, vy, x, y = cv2.fitLine(selected.astype(np.float32), cv2.DIST_L2,
                                   0, .01, .01).reshape(4)
        direction = np.array([float(vx), float(vy)])
        direction /= max(1e-9, np.linalg.norm(direction))
        if abs(float(direction @ along)) < math.cos(math.radians(25.0)):
            return None
        point = np.array([float(x), float(y)])
        fit_normal = np.array([-direction[1], direction[0]])
        residual = float(np.median(np.abs((selected-point) @ fit_normal)))
        expected_mid = (start+end)/2
        signed = float((point-expected_mid) @ fit_normal)
        return {'direction': direction, 'normal': fit_normal, 'point': point,
                'residual_px': residual, 'offset_px': signed,
                'samples': len(selected)}

    def track_frame(self, blue_mask, odom_from_camera, camera_matrix, stamp):
        """Track blue sides only inside the projected ROI."""
        stamp = float(stamp)
        projected = self.project(odom_from_camera, camera_matrix, blue_mask.shape)
        if projected is None:
            self.visible_edges = []
            self.last_rejection = 'projection_outside_image'
            return self._coast(stamp)
        corners, roi = projected
        x0, y0, x1, y1 = roi
        ys, xs = np.nonzero(blue_mask[y0:y1+1, x0:x1+1] > 0)
        points = np.column_stack((xs+x0, ys+y0)).astype(np.float64)
        fits = {}
        if len(points):
            for index, name in enumerate(EDGE_NAMES):
                fitted = self._fit_expected_edge(points, corners[index],
                                                 corners[(index+1) % 4])
                if fitted is not None:
                    fits[name] = fitted
        self.visible_edges = list(fits)
        rows = np.array([fit['normal'] for fit in fits.values()], np.float64)
        values = np.array([fit['offset_px'] for fit in fits.values()], np.float64)
        rank = int(np.linalg.matrix_rank(rows)) if len(rows) else 0
        enough = len(fits) >= 3 or (len(fits) >= 2 and rank >= 2)
        self.observed_components = []
        if rank:
            delta = np.linalg.lstsq(rows, values, rcond=None)[0]
            predicted = np.array([
                camera_matrix[0, 0]*self.center_camera[0]/self.center_camera[2]
                + camera_matrix[0, 2],
                camera_matrix[1, 1]*self.center_camera[1]/self.center_camera[2]
                + camera_matrix[1, 2]])
            corrected = predicted+delta
            if rank >= 2:
                self.observed_components = ['lateral', 'vertical']
            else:
                dominant = np.abs(rows).mean(axis=0)
                self.observed_components = ['lateral' if dominant[0] >= dominant[1]
                                            else 'vertical']
            # Update only image-observable bearing components.  Depth remains
            # the projection of the immutable odom landmark.
            if 'lateral' in self.observed_components:
                self.center_camera[0] = ((corrected[0]-camera_matrix[0, 2])
                                         / camera_matrix[0, 0]*self.center_camera[2])
            if 'vertical' in self.observed_components:
                self.center_camera[1] = ((corrected[1]-camera_matrix[1, 2])
                                         / camera_matrix[1, 1]*self.center_camera[2])
        if not enough:
            self.last_rejection = ('one_dimension_only' if rank == 1
                                   else 'insufficient_nonparallel_edges')
            return self._coast(stamp)
        self.state = self.FRAME_TRACKED
        self.visual_stamp = stamp
        self.measurement_stamp = stamp
        self.last_rejection = None
        residual = max((fit['residual_px'] for fit in fits.values()), default=2.0)
        return self.snapshot(stamp, 'FRAME', residual_px=residual)

    def _coast(self, stamp):
        age = (math.inf if self.measurement_stamp is None
               else max(0.0, stamp-self.measurement_stamp))
        self.state = self.LOST if age > self.track_timeout else self.ODOM_COAST
        return self.snapshot(stamp, 'NONE' if self.state == self.LOST else 'ODOMETRY')

    def snapshot(self, stamp, source, residual_px=None):
        """Versioned-topic payload; prediction never refreshes measurement_stamp."""
        if not self.locked:
            return {
                'tracking_state': self.state,
                'measurement_source': source,
                'target_id': None,
                'measurement_stamp': None,
                'last_rejection': self.last_rejection,
                'acquisition_hits': self.candidate_hits,
                'candidates': self.candidates,
            }
        stamp = float(stamp)
        geometry_age = max(0.0, stamp-self.geometry_stamp)
        visual_age = None if self.visual_stamp is None else max(0.0, stamp-self.visual_stamp)
        measurement_age = max(0.0, stamp-self.measurement_stamp)
        focal = float(self.settings.get('_tracking_focal_px', 320.0))
        range_m = max(.05, float(self.center_camera[2]))
        pixel_error = 2.0 if residual_px is None else max(1.0, residual_px)
        base_uncertainty = max(.01, range_m*pixel_error/focal)
        # The unobserved component grows faster; no full pose is fabricated.
        missing = 2-len(self.observed_components)
        center_uncertainty = base_uncertainty+measurement_age*(.04+.04*missing)
        bearing_uncertainty = pixel_error/focal+measurement_age*(.01+.01*missing)
        return {
            'tracking_state': self.state,
            'measurement_source': source,
            'target_id': self.target_id,
            'class': self.target.get('class'),
            'measurement_stamp': self.measurement_stamp,
            'center': np.asarray(self.target['center']).tolist(),
            'center_camera': np.asarray(self.center_camera).tolist(),
            'distance_m': float(np.linalg.norm(self.center_camera)),
            'normal': np.asarray(self.target['normal']).tolist(),
            'visible_edges': list(self.visible_edges),
            'observed_components': list(self.observed_components),
            'projected_roi': self.projected_roi,
            'projected_corners': (None if self.projected_corners is None
                                  else np.asarray(self.projected_corners).tolist()),
            'geometry_age': geometry_age,
            'visual_age': visual_age,
            'center_uncertainty_m': center_uncertainty,
            'bearing_uncertainty_rad': bearing_uncertainty,
            'panel_locked': True,
            'candidates': self.candidates,
            'panel_side_support': dict(self.target.get('panel_side_support', {})),
            'measured_width_m': self.target.get('measured_width_m'),
            'measured_height_m': self.target.get('measured_height_m'),
            'last_rejection': self.last_rejection,
        }
