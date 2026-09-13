"""ROS adapters for observation-only RGB-D perception.

Stereo: left/right images + CameraInfo -> metric depth and validity image.
Window: registered RGB-D + CameraInfo + TF -> passages, markers and debug.
Status is STALE without recent processed input; an empty scene is healthy.
Neither node publishes flight commands or consumes simulator ground truth.
"""
import json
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

from .bar_geometry import bars
from .lidar_geometry import panel_direction, scan_points
from .opening_geometry import classify_border, colour_masks, openings
from .stereo_geometry import StereoDepth
from .window_geometry import (PassageTracker, colour_hole_quads, estimate_window,
                              transform_matrix)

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
                            ('disparities', 'block_size'))
        cv2.setNumThreads(1)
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
            'blue_frame_inner_width', 'blue_frame_inner_height',
            'blue_aperture_width', 'blue_aperture_height',
            'red_frame_inner_width', 'red_frame_inner_height',
            'red_aperture_width', 'red_aperture_height',
            'depth_tolerance', 'max_reprojection_error', 'max_aspect_error',
            'lidar_max_age', 'lidar_plane_tolerance', 'lidar_line_tolerance',
            'lidar_min_span', 'lidar_max_disagreement_deg',
            'surround_near_ratio', 'surface_facing_min',
            'surround_plane_tolerance', 'background_step_m', 'border_colour_ratio',
            'approach_distance', 'envelope_width', 'envelope_height', 'clearance_margin',
            'bar_min_aspect', 'bar_coverage_ratio', 'bar_depth_percentile',
            'bar_depth_evidence', 'bar_probe_evidence', 'bar_standoff_m',
            'bar_row_ratio', 'bar_thickness_min_m', 'bar_thickness_max_m',
            'bar_rim_overlap',
            'ground_search_top', 'ground_plane_tolerance', 'ground_level_min'),
            ('blue_h_min', 'blue_h_max', 'red_h_low_max', 'red_h_high_min',
             'saturation_min', 'value_min', 'min_contour_area_px', 'min_quad_side_px',
             'border_band_px', 'min_opening_area_px', 'min_surface_area_px', 'behind_close_px', 'surround_ring_px', 'quad_match_px',
             'lidar_min_points', 'bar_min_area_px', 'bar_min_span_px',
             'bar_min_thickness_px', 'bar_probe_px', 'ground_min_points'))
        self.declare_parameter('bar_classes', rclpy.Parameter.Type.STRING)
        self.cfg['bar_classes'] = self.get_parameter('bar_classes').value
        self.declare_parameter('bars_after_gate', rclpy.Parameter.Type.BOOL)
        # Procurar barra enquanto o veiculo ainda esta atravessando o portao
        # nao serve para nada — o `bar_cross` esta calado ate receber o bastao
        # — e custa: medido em voo, o quadro subiu de 44 ms para 81 ms com o
        # detector de barra ligado. Aqui ele so acorda quando a travessia do
        # portao terminou, pelo mesmo bastao que o comportamento usa.
        self.bars_armed = not self.get_parameter('bars_after_gate').value
        if not self.bars_armed:
            self.create_subscription(String, '/autonomy/precision/status',
                                     self.on_window_stage, 10)
        cv2.setNumThreads(1)
        self.bridge = CvBridge()
        self.info = None
        self.confidence = None
        self.scan = None
        self.last_stamp = -float('inf')
        self.next_stamp = None
        self.last_wall = -float('inf')
        self.tracker = PassageTracker()
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.passages = self.create_publisher(String, '/perception/passages', 10)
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
        if data.get('stage') == 'done' and 'traverse' in data.get('completed_stages', []):
            self.bars_armed = True

    def on_info(self, msg):
        self.info = msg

    def on_confidence(self, msg):
        self.confidence = msg

    def on_scan(self, msg):
        self.scan = msg

    def panel_scan(self, stamp, camera_frame):
        """Scan returns in the camera optical frame, or None.

        A stale scan is worse than none: the yaw it carries would be the yaw
        of a wall the vehicle has already turned away from.
        """
        scan = self.scan
        if scan is None or abs(stamp_seconds(scan.header)-stamp) > self.cfg['lidar_max_age']:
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
        bgr = self.bridge.imgmsg_to_cv2(rgb, 'bgr8').copy()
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
        # Depth decides where a passage is; colour only names it. An unpainted
        # hole and a painted flat square both die before PnP runs.
        masks = colour_masks(bgr, self.cfg)
        candidates = openings(depth, matrix, self.cfg)
        # O LiDAR mede bem justamente a rotacao que a camera de frente nao ve.
        scan = self.panel_scan(stamp, rgb.header.frame_id)
        quads = {name: colour_hole_quads(mask, self.cfg)[1] for name, mask in masks.items()}
        observations = []
        unpainted = 0
        for opening in candidates:
            name, ratios = classify_border(opening, masks, self.cfg)
            if name is None:
                unpainted += 1
                continue
            quad, edge = self.refine(opening, quads[name])
            # A borda de cor e a tinta; a borda de depth e o vao do painel
            # atras dela. Sao dimensoes diferentes, e trocar uma pela outra
            # escala a pose ao longo do raio.
            kind = 'frame_inner' if edge == 'colour' else 'aperture'
            panel = (None if scan is None else
                     panel_direction(scan, opening['plane_normal'],
                                     opening['plane_centre'], self.cfg))
            estimate = estimate_window(quad, depth, matrix, masks[name], self.cfg,
                                       self.cfg[f'{name}_{kind}_width'],
                                       self.cfg[f'{name}_{kind}_height'],
                                       plane=(opening['plane_normal'], opening['plane_centre']),
                                       line=None if panel is None else panel['direction'])
            if estimate is None:
                continue
            estimate['class'] = name
            estimate['edge_source'] = edge
            estimate['border_colour_ratio'] = ratios[name]
            estimate['measured_edge'] = kind
            estimate['lidar'] = None if panel is None else {
                k: panel[k] for k in ('points', 'span_m', 'residual_m', 'distance_m',
                                      'off_plane_deg')}
            for key in ('surround_ratio', 'surround_depth_m', 'far_ratio',
                        'surround_plane_residual_m', 'area_px'):
                estimate[key] = opening[key]
            step = opening['background_step_m']
            estimate['background_step_m'] = None if step == float('inf') else step
            estimate['background_beyond_range'] = step == float('inf')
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
            # Fit reports the aperture behind the paint, which is what the
            # vehicle flies through; PnP measured the painted edge.
            aperture = (self.cfg[name+'_aperture_width'], self.cfg[name+'_aperture_height'])
            estimate['frame_inner_width_m'] = self.cfg[name+'_frame_inner_width']
            estimate['frame_inner_height_m'] = self.cfg[name+'_frame_inner_height']
            estimate['aperture_width_m'], estimate['aperture_height_m'] = aperture
            estimate['geometric_fit'] = (
                aperture[0] > self.cfg['envelope_width']+2*self.cfg['clearance_margin']
                and aperture[1] > self.cfg['envelope_height']+2*self.cfg['clearance_margin'])
            estimate['flight_authorized'] = False
            observations.append(estimate)
            colour = (255, 120, 0) if name == 'blue' else (0, 120, 255)
            cv2.polylines(bgr, [quad.astype(np.int32)], True, colour, 2)
            cv2.putText(bgr, f"{name} {estimate['distance_m']:.2f} m {estimate['state']}"
                        f"{'' if estimate['geometric_fit'] else ' NAO CABE'}",
                        tuple(quad[0].astype(int)), cv2.FONT_HERSHEY_SIMPLEX, .45, colour, 1)
        obstacles = (self.crossbars(depth, masks, matrix, rotation, translation,
                                    bgr, candidates) if self.bars_armed else [])
        self.bars.publish(String(data=json.dumps(
            {'schema_version': 1, 'frame_id': 'odom', 'stamp': stamp,
             'bars': obstacles}, allow_nan=False)))
        self.tracker.update(observations, stamp)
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
        if self.debug.get_subscription_count():
            output = self.bridge.cv2_to_imgmsg(bgr, 'bgr8')
            output.header = rgb.header
            self.debug.publish(output)
        self.last_wall = time.monotonic()
        self.status.publish(String(data=json.dumps({
            'state': 'OK', 'stamp': stamp, 'detections': len(observations),
            'depth_openings': len(candidates), 'unpainted_openings': unpainted,
            'bars': len(obstacles), 'bars_armed': self.bars_armed,
            'bars_measured': sum(1 for b in obstacles if b['range_m'] is not None),
            'lidar_available': scan is not None,
            'confidence_used': confidence_used, 'debug_subscribers': self.debug.get_subscription_count(),
            'processing_ms': (self.last_wall-started)*1000})))

    def crossbars(self, depth, masks, matrix, rotation, translation, bgr, openings):
        """Barras do caminho, com o topo em odom quando ha alcance medido.

        O topo em odom e o unico numero de que a subida precisa, e e o unico
        que vale a pena publicar: altura relativa ao eixo optico depende da
        atitude do veiculo no instante do quadro, e quem consome nao tem esse
        instante. Sem alcance nao ha ponto — a barra e publicada vista e nao
        medida, e a decisao vertical fica com o LiDAR e com a cota do perfil
        (ADR 0015), que e onde ela ja estava.
        """
        fx, fy = matrix[0][0], matrix[1][1]
        cx, cy = matrix[0][2], matrix[1][2]
        published = []
        for bar in bars(depth, masks, matrix, self.cfg, openings=openings):
            x0, top, x1, bottom = bar['box']
            point = base = None
            if bar['range_m'] is not None:
                middle = (x0+x1)/2
                def odom(row):
                    camera = np.array([(middle-cx)/fx*bar['range_m'],
                                       (row-cy)/fy*bar['range_m'], bar['range_m']])
                    return (rotation @ camera+translation).tolist()
                point, base = odom(top), odom(bottom)
            published.append({
                'class': bar['class'], 'range_m': bar['range_m'],
                'top_point': point, 'top_height_m': bar['top_height_m'],
                'bottom_point': base, 'bottom_height_m': bar['bottom_height_m'],
                'box': [float(v) for v in bar['box']],
                'width_m': bar['width_m'], 'span_px': bar['span_px'],
                'thickness_px': bar['thickness_px'], 'coverage': bar['coverage'],
                'depth_support': bar['depth_support'],
                'clearance_below_m': bar['below_m'],
                'implied_thickness_m': bar['implied_thickness_m']})
            colour = (255, 120, 0) if bar['class'] == 'blue' else (0, 120, 255)
            cv2.rectangle(bgr, (int(x0), int(top)), (int(x1), int(bottom)), colour, 2)
            label = ('barra sem alcance' if bar['range_m'] is None
                     else f"barra {bar['range_m']:.2f} m")
            cv2.putText(bgr, label, (int(x0), max(12, int(top)-4)),
                        cv2.FONT_HERSHEY_SIMPLEX, .45, colour, 1)
        return published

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
        rclpy.spin(node)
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
