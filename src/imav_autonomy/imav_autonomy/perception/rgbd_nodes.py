"""ROS adapters for observation-only RGB-D perception.

Stereo: left/right images + CameraInfo -> metric depth and validity image.
Window: registered RGB-D + CameraInfo + TF -> passages, markers and debug.
The horizontal scan derived from the depth lives in depth_scan.py.
Status is STALE without recent processed input; an empty scene is healthy.
Neither node publishes flight commands or consumes simulator ground truth.
"""
import json
import math
import time

import cv2
import message_filters
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Point
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from ..precision.handover import room_crossing_requested, tubes_handover_complete
from ..runtime import release_after_failed_take
from .bar_geometry import (BarTracker, ClimbRateEstimator, bars,
                          triangulate_bar_top_by_odom_parallax)
from .scan_geometry import panel_direction, scan_points
from .opening_geometry import (classify_border, colour_masks,
                               colour_on_opening_plane, openings)
from .stereo_geometry import StereoDepth
from .window_geometry import (PassageTracker, WindowTargetTracker,
                              colour_hole_quads, estimate_window,
                              metric_size_matches, transform_matrix,
                              window_handover_complete)

IMAGE_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)


def stamp_seconds(header):
    return header.stamp.sec+header.stamp.nanosec*1e-9


def settings(node, floats=(), integers=()):
    result = {}
    for names, kind in ((floats, rclpy.Parameter.Type.DOUBLE),
                        (integers, rclpy.Parameter.Type.INTEGER)):
        for name in names:
            node.declare_parameter(name, kind, ParameterDescriptor(read_only=True))
            result[name] = node.get_parameter(name).value
    return result


class StereoDepthNode(Node):
    def __init__(self):
        super().__init__('stereo_depth')
        self.cfg = settings(self, ('max_rate', 'min_depth', 'max_depth', 'max_age'),
                            ('disparities', 'block_size', 'threads'))
        cv2.setNumThreads(int(self.cfg['threads']))
        self.engine = StereoDepth(self.cfg['disparities'], self.cfg['block_size'])
        self.bridge = CvBridge()
        self.info = {}
        self.last_stamp = -float('inf')
        self.next_stamp = None
        self.last_wall = -float('inf')
        self.pub = self.create_publisher(Image, '/perception/depth/image', qos_profile_sensor_data)
        self.conf = self.create_publisher(Image, '/perception/depth/confidence', qos_profile_sensor_data)
        self.status = self.create_publisher(String, '/perception/depth/status', 10)
        for side in ('left', 'right'):
            self.create_subscription(CameraInfo, side+'/camera_info',
                                     lambda msg, key=side: self.info.update({key: msg}),
                                     qos_profile_sensor_data)
        self.inputs = [message_filters.Subscriber(self, Image, side+'/image',
                                                  qos_profile=IMAGE_QOS)
                       for side in ('left', 'right')]
        self.sync = message_filters.TimeSynchronizer(self.inputs, 3)
        self.sync.registerCallback(self.on_pair)
        self.wall_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.5, self.watchdog, clock=self.wall_clock)

    def watchdog(self):
        if time.monotonic()-self.last_wall > 1.0:
            self.status.publish(String(data=json.dumps({'state': 'STALE'})))

    def on_pair(self, left, right):
        stamp = stamp_seconds(left.header)
        if stamp <= self.last_stamp or (self.next_stamp is not None and stamp < self.next_stamp-0.001):
            return
        if set(self.info) != {'left', 'right'}:
            return
        age = self.get_clock().now().nanoseconds/1e9-stamp
        if not -0.05 <= age <= self.cfg['max_age']:
            return
        for side, msg in (('left', left), ('right', right)):
            info = self.info[side]
            if (info.width, info.height, info.header.frame_id) != (msg.width, msg.height, msg.header.frame_id):
                return
        self.last_stamp = stamp
        self.next_stamp = max(self.next_stamp or stamp, stamp-1/self.cfg['max_rate'])+1/self.cfg['max_rate']
        started = time.monotonic()
        depth, confidence = self.engine.compute(
            self.bridge.imgmsg_to_cv2(left, 'mono8'), self.bridge.imgmsg_to_cv2(right, 'mono8'),
            self.info['left'].p, self.info['right'].p, self.cfg['min_depth'], self.cfg['max_depth'])
        for publisher, array in ((self.conf, confidence), (self.pub, depth)):
            output = self.bridge.cv2_to_imgmsg(array, '32FC1')
            output.header = left.header
            publisher.publish(output)
        self.last_wall = time.monotonic()
        self.status.publish(String(data=json.dumps({
            'state': 'OK', 'stamp': stamp, 'processing_ms': (self.last_wall-started)*1000,
            'valid_ratio': float(np.isfinite(depth).mean())})))


class WindowRGBDNode(Node):
    def __init__(self):
        super().__init__('window_rgbd')
        self.cfg = settings(self, (
            'max_rate', 'min_depth', 'max_depth', 'gate_depth', 'max_age',
            'sync_tolerance', 'opening_far_ratio', 'opening_evidence_ratio',
            'dark_opening_ratio', 'dark_opening_value',
            'window_confirmation_time', 'window_side_support_min',
            'window_size_tolerance',
            'blue_frame_inner_width', 'blue_frame_inner_height',
            'blue_aperture_width', 'blue_aperture_height',
            'red_frame_inner_width', 'red_frame_inner_height',
            'red_aperture_width', 'red_aperture_height',
            'depth_tolerance', 'max_reprojection_error', 'max_aspect_error',
            'scan_max_age', 'scan_plane_tolerance', 'scan_line_tolerance',
            'scan_min_span', 'scan_max_disagreement_deg',
            'surround_near_ratio', 'surface_facing_min',
            'surround_plane_tolerance', 'background_step_m', 'border_colour_ratio',
            'approach_distance', 'envelope_width', 'envelope_height', 'clearance_margin',
            'bar_min_aspect', 'bar_coverage_ratio', 'bar_depth_percentile',
            'bar_depth_evidence', 'bar_probe_evidence', 'bar_standoff_m',
            'bar_row_ratio', 'bar_thickness_min_m', 'bar_thickness_max_m',
            'bar_diameter_red', 'bar_diameter_blue',
            'bar_rim_overlap', 'bar_confirmation_time',
            'bar_exit_margin_ratio', 'bar_missing_time',
            'ground_search_top', 'ground_plane_tolerance', 'ground_level_min'),
            ('blue_h_min', 'blue_h_max', 'red_h_low_max', 'red_h_high_min',
             'saturation_min', 'value_min', 'min_contour_area_px', 'min_quad_side_px',
             'border_band_px', 'min_opening_area_px', 'min_surface_area_px', 'behind_close_px', 'surround_ring_px', 'quad_match_px',
             'scan_min_points', 'bar_min_area_px', 'bar_min_span_px',
             'bar_min_thickness_px', 'bar_geom_max_thickness_px', 'bar_probe_px', 'ground_min_points'))
        self.declare_parameter('bar_classes', rclpy.Parameter.Type.STRING)
        self.cfg['bar_classes'] = self.get_parameter('bar_classes').value
        for name in ('window_colour', 'window_colour_after_release'):
            self.declare_parameter(name, rclpy.Parameter.Type.STRING)
            self.cfg[name] = self.get_parameter(name).value
        self.declare_parameter('bars_after_gate', rclpy.Parameter.Type.BOOL)
        # Procurar barra enquanto o veiculo ainda esta atravessando o portao
        # nao serve para nada — o `bar_cross` esta calado ate receber o bastao
        # — e custa: medido em voo, o quadro subiu de 44 ms para 81 ms com o
        # detector de barra ligado. Aqui ele so acorda quando a travessia do
        # portao terminou, pelo mesmo bastao que o comportamento usa.
        self.bars_armed = not self.get_parameter('bars_after_gate').value
        self.bar_climbing = False
        # Mede subida por ganho de z em odom na janela da track atual — nao
        # pelo estagio/velocidade que o `bar_cross` propos. Ver ADR 0018.
        self.bar_climb = ClimbRateEstimator()
        # Historico (camera_odom, raio_do_topo_odom) da barra em foco, para
        # triangular o topo por paralaxe vertical quando a depth nao mede.
        # Reinicia sempre que a track do BarTracker muda (ver `_accumulate_
        # bar_parallax`); tamanho limitado so para nao crescer sem fim numa
        # track parada por muito tempo.
        self._bar_parallax_track = None
        self._bar_parallax_observations = []
        self.bar_decision = {}
        if not self.bars_armed:
            self.create_subscription(String, '/autonomy/precision/status',
                                     self.on_window_stage, 10)
        self.create_subscription(String, '/autonomy/bar/status',
                                 self.on_bar_status, 10)
        # A segunda janela da Missao 1 so existe depois do desvio dos tubos;
        # o mesmo bastao que rearma o `window_traverse` libera o tracker aqui,
        # e uma unica vez — o status de `done` continua chegando a 20 Hz.
        self.window_released = False
        self.create_subscription(String, '/autonomy/tubes/status',
                                 self.on_tubes_status, 10)
        # A sala escura (Missao 2) pede mais uma travessia: o mesmo pedido que
        # rearma o `window_traverse` libera o tracker, uma vez, e para o vao AZUL
        # (decisao da equipe: sempre o maior).
        self.room_released = False
        self.create_subscription(String, '/autonomy/room_inspect/status',
                                 self.on_room_status, 10)
        cv2.setNumThreads(1)
        self.bridge = CvBridge()
        self.info = None
        self.confidence = None
        self.scan = None
        self.last_stamp = -float('inf')
        self.next_stamp = None
        self.last_wall = -float('inf')
        self.tracker = PassageTracker()
        self.window_tracker = WindowTargetTracker(self.cfg)
        # Um tracker por cor. Com um tracker so, a faixa mais alta ganhava e o
        # comportamento errado recebia a barra da outra manobra: no run
        # 20260913T044744 o `bar_cross` subiu ate o teto contra as azuis.
        wanted = [c.strip() for c in self.cfg['bar_classes'].split(',') if c.strip()] or ['red']
        self.bar_trackers = {name: BarTracker(self.cfg) for name in wanted}
        self.bar_tracker_class = 'red' if 'red' in wanted else wanted[0]
        self.bar_tracker = self.bar_trackers[self.bar_tracker_class]
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.passages = self.create_publisher(String, '/perception/passages', 10)
        self.window_track = self.create_publisher(String, '/perception/window_track', 10)
        self.bars = self.create_publisher(String, '/perception/bars', 10)
        self.markers = self.create_publisher(MarkerArray, '/perception/markers', 10)
        self.debug = self.create_publisher(Image, '/perception/debug/image', qos_profile_sensor_data)
        self.status = self.create_publisher(String, '/perception/status', 10)
        self.create_subscription(CameraInfo, 'camera_info', self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, 'confidence', self.on_confidence, qos_profile_sensor_data)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.inputs = [message_filters.Subscriber(self, Image, topic,
                                                  qos_profile=qos_profile_sensor_data)
                       for topic in ('rgb', 'depth')]
        self.sync = message_filters.ApproximateTimeSynchronizer(
            self.inputs, 20, self.cfg['sync_tolerance'])
        self.sync.registerCallback(self.on_rgbd)
        self.wall_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.5, self.watchdog, clock=self.wall_clock)

    def on_window_stage(self, msg):
        """O bastao do portao: depois dele, procurar barra passa a fazer sentido."""
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        if window_handover_complete(data):
            self.bars_armed = True

    def on_tubes_status(self, msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        if not self.window_released and tubes_handover_complete(data):
            self.window_tracker.release()
            self.tracker = PassageTracker()
            self.window_released = True

    def on_room_status(self, msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        if not self.room_released and room_crossing_requested(data):
            self.window_tracker.release('blue', dark_interior=True)
            self.tracker = PassageTracker()
            self.room_released = True

    def on_bar_status(self, msg):
        """Snapshot for the debug overlay only. Never feeds a decision back:
        `bar_climbing` (what the tracker actually uses) comes from odom, not
        from the behaviour's own proposed stage/velocity — see `on_rgbd`."""
        try:
            self.bar_decision = json.loads(msg.data)
        except ValueError:
            return

    def on_info(self, msg):
        self.info = msg

    def on_confidence(self, msg):
        self.confidence = msg

    def on_scan(self, msg):
        self.scan = msg

    def panel_scan(self, stamp, camera_frame):
        """Scan returns in the camera optical frame, or None.

        A stale scan is worse than none: the yaw it carries would be the yaw
        of a wall the vehicle has already turned away from. Since ADR 0020
        the scan is the depth_scan band of this same depth stream, so it is
        no longer evidence independent of the vision plane; it still fixes
        the yaw the frontal camera cannot observe (ADR 0010).
        """
        scan = self.scan
        if scan is None or abs(stamp_seconds(scan.header)-stamp) > self.cfg['scan_max_age']:
            return None
        try:
            tf = self.tf_buffer.lookup_transform(camera_frame, scan.header.frame_id,
                                                 rclpy.time.Time())
        except TransformException:
            return None
        t, q = tf.transform.translation, tf.transform.rotation
        rotation, translation = transform_matrix((t.x, t.y, t.z), (q.x, q.y, q.z, q.w))
        points = scan_points(scan, self.cfg['min_depth'], self.cfg['max_depth'])
        if not len(points):
            return None
        return points @ rotation.T + translation

    def watchdog(self):
        if time.monotonic()-self.last_wall > self.cfg['max_age']:
            self.status.publish(String(data=json.dumps({'state': 'STALE'})))
            clear = Marker(action=Marker.DELETEALL)
            self.markers.publish(MarkerArray(markers=[clear]))

    def on_rgbd(self, rgb, depth_msg):
        stamp = stamp_seconds(rgb.header)
        if stamp <= self.last_stamp or (self.next_stamp is not None and stamp < self.next_stamp-0.001):
            return
        info = self.info
        if info is None or (rgb.width, rgb.height) != (info.width, info.height):
            return
        if rgb.header.frame_id != depth_msg.header.frame_id or rgb.header.frame_id != info.header.frame_id:
            return
        age = self.get_clock().now().nanoseconds/1e9-stamp
        if not -0.05 <= age <= self.cfg['max_age']:
            return
        debug_enabled = bool(self.debug.get_subscription_count())
        source_bgr = self.bridge.imgmsg_to_cv2(rgb, 'bgr8')
        bgr = source_bgr.copy() if debug_enabled else source_bgr
        if depth_msg.encoding not in ('32FC1', '16UC1'):
            return
        depth = self.bridge.imgmsg_to_cv2(depth_msg).astype(np.float32)
        if depth_msg.encoding == '16UC1':
            depth *= 0.001
        if depth.shape != bgr.shape[:2]:
            return
        confidence_used = False
        if (self.confidence is not None and self.confidence.header == depth_msg.header
                and self.confidence.encoding == '32FC1'):
            confidence = self.bridge.imgmsg_to_cv2(self.confidence)
            if confidence.shape == depth.shape:
                depth[(~np.isfinite(confidence)) | (confidence >= 100)] = np.nan
                confidence_used = True
        try:
            tf = self.tf_buffer.lookup_transform('odom', rgb.header.frame_id,
                                                rclpy.time.Time.from_msg(rgb.header.stamp))
        except TransformException:
            self.status.publish(String(data=json.dumps({'state': 'WAITING_TF', 'stamp': stamp})))
            return
        t, q = tf.transform.translation, tf.transform.rotation
        rotation, translation = transform_matrix((t.x, t.y, t.z), (q.x, q.y, q.z, q.w))
        self.last_stamp = stamp
        self.next_stamp = max(self.next_stamp or stamp, stamp-1/self.cfg['max_rate'])+1/self.cfg['max_rate']
        started = time.monotonic()
        matrix = np.asarray(info.p).reshape(3, 4)[:, :3].copy()
        self.cfg['_tracking_focal_px'] = float(min(matrix[0, 0], matrix[1, 1]))
        masks = colour_masks(source_bgr, self.cfg)
        scan = self.panel_scan(stamp, rgb.header.frame_id)
        observations, candidates, unpainted = [], [], 0
        acquisition_trace = []
        if not self.window_tracker.locked:
            # Phase 1: global depth-first acquisition.  Colour only labels
            # geometric holes and all raw observations remain on /passages.
            dark = None
            if self.room_released:
                # Sala escura: o interior nao tem profundidade; vale a escuridao.
                # Maior canal, nao luminancia: a moldura AZUL tem luminancia ~29 e
                # viraria parte do vao.
                dark = source_bgr.max(axis=2) < self.cfg['dark_opening_value']
            candidates = openings(depth, matrix, self.cfg, trace=acquisition_trace, dark=dark)
            for opening in candidates:
                name, ratios = classify_border(opening, masks, self.cfg)
                if name is None:
                    unpainted += 1
                    continue
                # Separate equal-colour objects by depth before looking for
                # the painted square.  In the last blue window, its frame and
                # the blue obstacle behind it otherwise become one solid HSV
                # component and contaminate the border depth estimate.
                plane_mask = colour_on_opening_plane(
                    masks[name], depth, matrix, opening, self.cfg)
                quads = colour_hole_quads(plane_mask, self.cfg)[1]
                quad, edge = self.refine(opening, quads)
                kind = 'frame_inner' if edge == 'colour' else 'aperture'
                panel = (None if scan is None else
                         panel_direction(scan, opening['plane_normal'],
                                         opening['plane_centre'], self.cfg))
                estimate = estimate_window(
                    quad, depth, matrix, plane_mask, self.cfg,
                    self.cfg[f'{name}_{kind}_width'],
                    self.cfg[f'{name}_{kind}_height'],
                    plane=(opening['plane_normal'], opening['plane_centre']),
                    line=None if panel is None else panel['direction'])
                if estimate is None:
                    continue
                aperture = (self.cfg[name+'_aperture_width'],
                            self.cfg[name+'_aperture_height'])
                measured = (opening['measured_width_m'], opening['measured_height_m'])
                estimate.update({
                    'class': name,
                    'edge_source': edge,
                    'border_colour_ratio': ratios[name],
                    'measured_edge': kind,
                    'scan': (None if panel is None else {
                        k: panel[k] for k in ('points', 'span_m', 'residual_m',
                                              'distance_m', 'off_plane_deg',
                                              'panel_range_m',
                                              'plane_disagreement_m',
                                              'horizontal_gap_m') if k in panel}),
                    'panel_confirmed': (panel is not None
                                        and panel['plane_disagreement_m']
                                        <= self.cfg['scan_plane_tolerance']),
                    'panel_side_support': opening['panel_side_support'],
                    'measured_width_m': measured[0],
                    'measured_height_m': measured[1],
                    'dimension_compatible': metric_size_matches(
                        measured, aperture, self.cfg['window_size_tolerance']),
                    'background_depth_state': opening['background_depth_state'],
                    'background_measured_ratio': opening['background_measured_ratio'],
                    'missing_depth_ratio': opening['missing_depth_ratio'],
                    'panel_surface_ratio': opening['panel_surface_ratio'],
                })
                for key in ('surround_ratio', 'surround_depth_m', 'far_ratio',
                            'surround_plane_residual_m', 'area_px', 'depth_evidence'):
                    estimate[key] = opening[key]
                estimate['background_step_m'] = opening['background_step_m']
                estimate['background_beyond_range'] = False
                estimate['distance_m'] = float(np.linalg.norm(estimate['center']))
                estimate['center_camera'] = estimate['center'].copy()
                estimate['normal_camera'] = estimate['rotation'][:, 2].copy()
                estimate['center'] = rotation @ estimate['center']+translation
                estimate['corners'] = estimate['corners'] @ rotation.T+translation
                estimate['rotation'] = rotation @ estimate['rotation']
                normal = estimate['rotation'][:, 2]
                estimate['normal'] = normal
                estimate['entry'] = estimate['center']-normal*self.cfg['approach_distance']
                estimate['exit'] = estimate['center']+normal*self.cfg['approach_distance']
                estimate['frame_inner_width_m'] = self.cfg[name+'_frame_inner_width']
                estimate['frame_inner_height_m'] = self.cfg[name+'_frame_inner_height']
                estimate['aperture_width_m'], estimate['aperture_height_m'] = aperture
                estimate['geometric_fit'] = (
                    aperture[0] > self.cfg['envelope_width']+2*self.cfg['clearance_margin']
                    and aperture[1] > self.cfg['envelope_height']+2*self.cfg['clearance_margin'])
                estimate['flight_authorized'] = False
                observations.append(estimate)
                if debug_enabled:
                    colour = (255, 120, 0) if name == 'blue' else (0, 120, 255)
                    cv2.polylines(bgr, [quad.astype(np.int32)], True, colour, 2)
                    supports = '/'.join(f"{opening['panel_side_support'][side]:.2f}"
                                        for side in ('left', 'right', 'top', 'bottom'))
                    cv2.putText(
                        bgr, f"{name} {estimate['distance_m']:.2f}m sides={supports}",
                        tuple(quad[0].astype(int)), cv2.FONT_HERSHEY_SIMPLEX,
                        .42, colour, 1)
            self.tracker.update(observations, stamp)
            track = self.window_tracker.update_geometry(observations, stamp)
        else:
            # Phase 2: no global candidate search.  Only the saved target's
            # projected ROI is inspected for frame evidence — of the target's
            # own colour. With the blue mask hard-coded, the red window (400 x
            # 400, 1 pt) was acquired and lost on the next tick with
            # 'insufficient_nonparallel_edges' (run 20260913T212928).
            target = self.window_tracker.target or {}
            colour = target.get('class') or self.window_tracker.wanted
            track = self.window_tracker.track_frame(
                masks.get(colour, masks['blue']), (rotation, translation), matrix, stamp)

        track_payload = {'schema_version': 1, 'frame_id': 'odom', 'stamp': stamp,
                         **track}
        self.window_track.publish(String(data=json.dumps(track_payload,
                                                         allow_nan=False)))

        raw_obstacles = (self.crossbars(depth, masks, matrix, rotation, translation,
                                        bgr if debug_enabled else None, candidates)
                         if self.bars_armed else [])
        # Subida medida por odom, na janela da track atual (`first_seen` e a
        # chave: uma track nova reinicia a origem). `translation[2]` e a
        # camera em `odom`, do mesmo lookup de TF que ja localiza a barra —
        # nenhum processo novo, nenhum topico novo.
        self.bar_climbing = self.bar_climb.update(
            self.bar_tracker.first_seen, translation[2], stamp)
        tracks, confirmed_bar = {}, []
        for name, tracker in self.bar_trackers.items():
            own = [bar for bar in raw_obstacles if bar['class'] == name]
            tracks[name] = tracker.update(own, stamp, depth.shape[0],
                                          climbing=self.bar_climbing)
            if own and tracks[name]['tracking_state'] in (BarTracker.TRACKED,
                                                          BarTracker.EXITING_BOTTOM):
                confirmed_bar.append(own[0])
        bar_track = tracks[self.bar_tracker_class]
        self.bars.publish(String(data=json.dumps(
            {'schema_version': 1, 'frame_id': 'odom', 'stamp': stamp,
             'bars': confirmed_bar, 'tracking_state': bar_track['tracking_state'],
             'visual_cleared': bar_track['visual_cleared'],
             'tracker': bar_track, 'trackers': tracks}, allow_nan=False)))
        serial = [{k: v.tolist() if isinstance(v, np.ndarray) else v for k, v in o.items()}
                  for o in observations]
        self.passages.publish(String(data=json.dumps({'schema_version': 1, 'frame_id': 'odom',
                             'stamp': stamp, 'passages': serial}, allow_nan=False)))
        self.publish_markers(observations, rgb.header)
        # `get_subscription_count` conta so assinante compativel, e este
        # publisher e BEST_EFFORT: um `ros2 topic echo` sem
        # --qos-reliability best_effort nao casa, nao conta, e o no nunca
        # publica. O tópico parece morto justamente para o comando mais
        # natural de inspecao, entao o numero de ouvintes vai no status.
        if debug_enabled:
            self.draw_tracking_debug(bgr, track, bar_track, self.bar_decision)
            output = self.bridge.cv2_to_imgmsg(bgr, 'bgr8')
            output.header = rgb.header
            self.debug.publish(output)
        self.last_wall = time.monotonic()
        self.status.publish(String(data=json.dumps({
            'state': 'OK', 'stamp': stamp, 'detections': len(observations),
            'depth_openings': len(candidates), 'unpainted_openings': unpainted,
            # Por que a busca geometrica recusou o que recusou (as seis primeiras
            # rejeicoes do quadro): sem isto, "nao achou o vao" e uma informacao so.
            'opening_rejections': acquisition_trace[:6],
            'window_tracking_state': track['tracking_state'],
            'window_measurement_source': track['measurement_source'],
            'window_target_id': track.get('target_id'),
            'window_panel_locked': track.get('panel_locked', False),
            'window_projected_roi': track.get('projected_roi'),
            'window_projected_corners': track.get('projected_corners'),
            'window_visible_edges': track.get('visible_edges', []),
            'window_observed_components': track.get('observed_components', []),
            'window_side_support': track.get('panel_side_support', {}),
            'window_measured_size_m': [track.get('measured_width_m'),
                                       track.get('measured_height_m')],
            'window_visual_age': track.get('visual_age'),
            'window_geometry_age': track.get('geometry_age'),
            'window_uncertainty_m': track.get('center_uncertainty_m'),
            'window_bearing_uncertainty_rad': track.get('bearing_uncertainty_rad'),
            'window_last_rejection': track.get('last_rejection'),
            'bars': len(confirmed_bar), 'bar_candidates': len(raw_obstacles),
            'bars_armed': self.bars_armed,
            'bar_tracking_state': bar_track['tracking_state'],
            'visual_cleared': bar_track['visual_cleared'],
            'bar_lost_reason': bar_track['lost_reason'],
            'bar_box': bar_track.get('box'),
            'bar_segment': bar_track.get('segment'),
            'bar_vertical_velocity_px_s': bar_track['vertical_velocity_px_s'],
            'bar_bottom_proximity_ratio': bar_track['bottom_proximity_ratio'],
            'scan_cleared': self.bar_decision.get('scan_cleared'),
            'odom_cleared': self.bar_decision.get('odom_cleared'),
            'bar_clearance_reason': self.bar_decision.get('clearance_reason'),
            'bars_measured': sum(1 for b in confirmed_bar if b['range_m'] is not None),
            # Uma linha por barra publicada, de todas as cores: o que o
            # comportamento recebeu (alcance pela espessura) e de onde saiu
            # (caixa, espessura, vao). `bar_box` acima e so do tracker
            # principal; no run 20260913T075635 o azul deu 0.155 m para uma
            # barra a 0.9 m e este rastro nao existia para dizer por que.
            'bars_detail': [{
                'class': b['class'], 'box': b['box'],
                'thickness_px': b['thickness_px'], 'span_px': b['span_px'],
                'range_geom_m': b['range_geom_m'], 'range_m': b['range_m'],
                'elevation_rad': b['elevation_rad'], 'coverage': b['coverage'],
                'detection_state': b['detection_state']} for b in raw_obstacles],
            'scan_available': scan is not None,
            'confidence_used': confidence_used, 'debug_subscribers': self.debug.get_subscription_count(),
            'processing_ms': (self.last_wall-started)*1000})))

    #: Historico maximo para a triangulacao por paralaxe. Generoso o
    #: suficiente para cobrir uma subida inteira a `max_rate` (30 Hz -> 4 s);
    #: nao e um parametro publico porque nao ha decisao de hardware ou
    #: cenario nele, so um teto de memoria.
    _BAR_PARALLAX_HISTORY = 120

    def _accumulate_bar_parallax(self, track_key, camera_odom, ray_odom):
        """Guarda (camera, raio) da barra em foco, so enquanto a track dura."""
        if track_key is None or track_key != self._bar_parallax_track:
            self._bar_parallax_track = track_key
            self._bar_parallax_observations = []
        self._bar_parallax_observations.append(
            (np.asarray(camera_odom, dtype=np.float64),
             np.asarray(ray_odom, dtype=np.float64)))
        if len(self._bar_parallax_observations) > self._BAR_PARALLAX_HISTORY:
            del self._bar_parallax_observations[0]

    def crossbars(self, depth, masks, matrix, rotation, translation, bgr, openings):
        """Barras do caminho, com o topo em odom quando ha alcance medido.

        O topo em odom e o unico numero de que a subida precisa, e e o unico
        que vale a pena publicar: altura relativa ao eixo optico depende da
        atitude do veiculo no instante do quadro, e quem consome nao tem esse
        instante. Sem alcance nao ha ponto — a barra e publicada vista e nao
        medida, e a decisao vertical fica com o LiDAR e com a cota do perfil
        (ADR 0015), que e onde ela ja estava.

        Quando a profundidade nao sustenta `range_m` (baseline horizontal
        contra estrutura horizontal, ADR 0016), a subida do proprio veiculo
        oferece uma segunda tentativa: baseline **vertical** contra a mesma
        estrutura, triangulada por `triangulate_bar_top_by_odom_parallax`.
        Preenche o topo so quando a depth nao preencheu — nunca finge medida.
        """
        fx, fy = matrix[0][0], matrix[1][1]
        cx, cy = matrix[0][2], matrix[1][2]
        bgr_width = depth.shape[1]
        published = []
        for index, bar in enumerate(bars(depth, masks, matrix, self.cfg, openings=openings)):
            x0, top, x1, bottom = bar['box']
            middle = (x0+x1)/2
            point = None
            range_source = None
            top_uncertainty = None
            if bar['range_m'] is not None:
                camera = np.array([(middle-cx)/fx*bar['range_m'],
                                   (top-cy)/fy*bar['range_m'], bar['range_m']])
                point = (rotation @ camera+translation).tolist()
                range_source = 'depth'
            if index == 0:
                # So a barra que o tracker de fato segue (a mais alta,
                # `bars()` ja devolve nessa ordem) acumula historico: as
                # outras nao tem continuidade de track para triangular.
                ray_camera = np.array([(middle-cx)/fx, (top-cy)/fy, 1.0])
                ray_odom = rotation @ ray_camera
                self._accumulate_bar_parallax(
                    self.bar_trackers.get(bar['class'], self.bar_tracker).first_seen,
                    translation, ray_odom)
                if point is None:
                    parallax = triangulate_bar_top_by_odom_parallax(
                        self._bar_parallax_observations, fy,
                        max_range_m=self.cfg['gate_depth'])
                    if parallax is not None:
                        # x,y do topo nao importam para a decisao (o
                        # `bar_cross` so le a componente z); usa a posicao da
                        # camera atual como aproximacao horizontal razoavel
                        # para o marcador de depuracao.
                        point = [float(translation[0]), float(translation[1]),
                                float(parallax['top_height_m'])]
                        range_source = 'climb_parallax'
                        top_uncertainty = parallax['top_height_uncertainty_m']
            # Geometria pela espessura aparente: o diametro do tubo e fixo no
            # rulebook (so a altura muda), entao `fy*D/espessura_px` e um
            # alcance que melhora de perto — o estereo destes tubos finos dava
            # 0.4-0.6 m a mais (ADR 0019, revisao 2). Com o raio do centro em
            # odom, o centro da barra vira uma posicao que o comportamento segue.
            diameter = self.cfg.get('bar_diameter_'+bar['class'])
            thickness_px = float(bar['thickness_px'])
            u, v = bar['center_px']
            ray_cam = np.array([(u-cx)/fx, (v-cy)/fy, 1.0])
            ray_odom = rotation @ ray_cam
            unit = ray_odom/np.linalg.norm(ray_odom)
            # So com o estereo a validar que isto e um tubo fino (`range_m`
            # medido = espessura implicita dentro da faixa do rulebook). Sem
            # esse portao, qualquer mancha da cor ganhava um alcance: no run
            # 20260913T075635 um blob azul de 103 px deu "barra a 0.155 m"
            # para a barra a 0.9 m e o bar_under desceu ate o piso atras de
            # um fundo que acompanhava o veiculo. A versao que voou tres
            # vezes (7ca1516) so publicava a borda com alcance medido.
            # ...ou, sem estereo, uma silhueta que so uma barra faz: espessura
            # ate `bar_geom_max_thickness_px` (0.06 m a >= 0.30 m sao 64 px) e
            # vao de pelo menos meio quadro. O estereo some abaixo de 0.8 m
            # numa barra horizontal (ADR 0016) e no run 20260913T203321 a
            # vermelha a 0.8 m veio 25-43 px, BAR_VISUAL_ONLY, e o bar_cross
            # avancou cego ate raspar nela; o fantasma azul do run 075635
            # tinha 103 px e continua fora.
            slim = (thickness_px <= self.cfg['bar_geom_max_thickness_px']
                    and bar['span_px'] >= 0.5*bgr_width)
            range_geom = (fy*diameter/thickness_px
                          if diameter and thickness_px > 0 and (bar['range_m'] is not None or slim)
                          else None)
            centre_geom = (None if range_geom is None
                           else (translation+range_geom*unit).tolist())
            published.append({
                'class': bar['class'], 'range_m': bar['range_m'],
                'range_geom_m': range_geom, 'diameter_m': diameter,
                'centre_point_geom': centre_geom,
                'elevation_rad': float(math.asin(max(-1.0, min(1.0, unit[2])))),
                'bearing_rad': float(-math.atan2(u-cx, fx)),
                'detection_state': bar['detection_state'],
                'top_point': point, 'top_height_m': bar['top_height_m'],
                'range_source': range_source,
                'top_height_uncertainty_m': top_uncertainty,
                'box': [float(v) for v in bar['box']],
                'rotated_box': [[float(v) for v in point]
                                for point in bar['rotated_box']],
                'segment': [[float(v) for v in point]
                            for point in bar['segment']],
                'center_px': [float(v) for v in bar['center_px']],
                'orientation_deg': bar['orientation_deg'],
                'width_m': bar['width_m'], 'span_px': bar['span_px'],
                'thickness_px': bar['thickness_px'], 'coverage': bar['coverage'],
                'depth_support': bar['depth_support'],
                'clearance_below_m': bar['below_m'],
                'implied_thickness_m': bar['implied_thickness_m']})
            if bgr is not None:
                colour = (255, 120, 0) if bar['class'] == 'blue' else (0, 120, 255)
                cv2.polylines(bgr, [np.rint(bar['rotated_box']).astype(np.int32)],
                              True, colour, 2)
                p0, p1 = np.rint(bar['segment']).astype(int)
                cv2.line(bgr, tuple(p0), tuple(p1), (0, 255, 255), 1)
                label = ('BAR_VISUAL_ONLY' if bar['range_m'] is None
                         else f"BAR_DEPTH_MEASURED {bar['range_m']:.2f}m")
                if range_geom is not None:
                    label += f' geom={range_geom:.2f}m'
                cv2.putText(bgr, label, (int(x0), max(12, int(top)-4)),
                            cv2.FONT_HERSHEY_SIMPLEX, .42, colour, 1)
        return published

    @staticmethod
    def draw_tracking_debug(bgr, window, bar, decision=None):
        """Compact overlay for tracker state, evidence and rejection reason."""
        decision = decision or {}
        roi = window.get('projected_roi')
        if roi is not None:
            cv2.rectangle(bgr, (int(roi[0]), int(roi[1])),
                          (int(roi[2]), int(roi[3])), (255, 255, 0), 1)
        corners = window.get('projected_corners')
        if corners is not None:
            cv2.polylines(bgr, [np.rint(corners).astype(np.int32)], True,
                          (255, 255, 0), 1)
        window_lines = [
            f"WINDOW {window.get('tracking_state')} src={window.get('measurement_source')}",
            f"edges={','.join(window.get('visible_edges', [])) or '-'} "
            f"age={window.get('visual_age')} unc={window.get('center_uncertainty_m')}",
            f"size={window.get('measured_width_m')}x{window.get('measured_height_m')} "
            f"reject={window.get('last_rejection')}",
            'sides='+','.join(f'{name}:{value:.2f}' for name, value in
                             window.get('panel_side_support', {}).items()),
        ]
        bar_lines = [
            f"BAR {bar.get('tracking_state')} vy={bar.get('vertical_velocity_px_s', 0):.1f}px/s",
            f"bottom={bar.get('bottom_proximity_ratio')} clear={bar.get('visual_cleared')}",
            f"lost={bar.get('lost_reason')}",
            (f"2/3 v={decision.get('visual_cleared')} "
             f"l={decision.get('scan_cleared')} o={decision.get('odom_cleared')} "
             f"why={decision.get('clearance_reason')}"),
        ]
        for index, label in enumerate(window_lines+bar_lines):
            cv2.putText(bgr, label, (8, 18+16*index), cv2.FONT_HERSHEY_SIMPLEX,
                        .38, (255, 255, 255), 1, cv2.LINE_AA)

    def refine(self, opening, quads):
        """Prefer the painted edge; fall back to the depth edge, and say which.

        A depth edge is fat and biased, so a pose from it is worth less. The
        consumer must be able to tell the two apart instead of guessing.
        """
        centre = opening['depth_quad'].mean(axis=0)
        near = [q for q in quads
                if np.linalg.norm(q.mean(axis=0)-centre) <= self.cfg['quad_match_px']]
        if not near:
            return opening['depth_quad'], 'depth'
        return min(near, key=lambda q: np.linalg.norm(q.mean(axis=0)-centre)), 'colour'

    def publish_markers(self, observations, header):
        markers = [Marker(action=Marker.DELETEALL)]
        for observation in observations:
            def marker(kind, offset):
                m = Marker()
                m.header.stamp = header.stamp
                m.header.frame_id = 'odom'
                m.ns = 'blue_window'
                m.id = observation['id']*10+offset
                m.type = kind
                m.action = Marker.ADD
                m.pose.orientation.w = 1.0
                m.color.a = 1.0
                m.color.g = 1.0 if observation['state'] == 'DEPTH_VERIFIED' else .5
                m.color.b = 1.0
                m.lifetime.sec = 1
                markers.append(m)
                return m
            outline = marker(Marker.LINE_STRIP, 0)
            outline.scale.x = .015
            corners = observation['corners']
            outline.points = [Point(x=float(x), y=float(y), z=float(z))
                              for x, y, z in np.vstack([corners, corners[0]])]
            arrow = marker(Marker.ARROW, 1)
            arrow.scale.x, arrow.scale.y, arrow.scale.z = .02, .05, .07
            arrow.points = [Point(x=float(x), y=float(y), z=float(z))
                            for x, y, z in (observation['entry'], observation['exit'])]
            for index, key in enumerate(('entry', 'exit'), 2):
                point = marker(Marker.SPHERE, index)
                point.scale.x = point.scale.y = point.scale.z = .07
                point.pose.position = Point(**dict(zip(('x', 'y', 'z'), map(float, observation[key]))))
            label = marker(Marker.TEXT_VIEW_FACING, 4)
            label.scale.z = .08
            label.pose.position = Point(**dict(zip(('x', 'y', 'z'), map(float, observation['center']))))
            label.text = f"window {observation['id']} {observation['state']}"
        self.markers.publish(MarkerArray(markers=markers))


def run(node_type):
    rclpy.init()
    node = node_type()
    try:
        while rclpy.ok():
            try:
                rclpy.spin_once(node, timeout_sec=0.1)
            except RuntimeError as error:
                # Um `take` que falha na desserializacao (visto no
                # health_supervisor: 'Unable to convert call argument') nao pode
                # derrubar o no — e com ele a pilha inteira, pela politica de
                # processos criticos. O contexto vivo diz que o erro e local.
                if not rclpy.ok():
                    break
                release_after_failed_take(node)
                node.get_logger().warning(f'take descartado e grupo liberado: {error}')
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def stereo_main():
    run(StereoDepthNode)


def window_main():
    run(WindowRGBDNode)
