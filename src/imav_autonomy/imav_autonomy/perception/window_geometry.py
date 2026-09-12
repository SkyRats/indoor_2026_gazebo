"""Blue window geometry from calibrated RGB-D; no ROS or simulator truth."""
import cv2
import numpy as np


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
        source = 'lidar_panel'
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
