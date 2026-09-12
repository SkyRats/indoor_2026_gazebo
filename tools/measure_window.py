#!/usr/bin/env python3
"""Observe RGB-D passages and compare with Gazebo truth (never commands flight).

Requires a registered active sim run. Truth is used only by this evaluator.
LinkStates has no header: comparisons require the camera to remain stationary.
"""
import argparse
import json
import math
import statistics
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from gazebo_msgs.msg import LinkStates
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String

from imav_autonomy.perception.window_geometry import transform_matrix


MATERIALS = {'IMAV/WindowFrameBlue': 'blue', 'IMAV/WindowFrameRed': 'red'}


def window_truth(model_file):
    """Frame positions from the arena asset, by class, not from detector config.

    Class matters: comparing a red window against blue truth would credit the
    detector with an error it never made, or hide one it did.
    """
    model = ET.parse(model_file).getroot()
    groups = {}
    for visual in model.findall('.//visual'):
        kind = MATERIALS.get(visual.findtext('material/script/name', ''))
        if kind is None:
            continue
        name = visual.attrib['name']
        pose = [float(x) for x in visual.findtext('pose').split()]
        groups.setdefault((kind, name.rsplit('_', 1)[0]), []).append(pose[:3])
    return {key: np.mean(points, axis=0)
            for key, points in groups.items() if len(points) == 4}


class Probe(Node):
    def __init__(self, truth, output):
        super().__init__('measure_window')
        self.truth = truth
        self.output = output
        self.camera = None
        self.camera_samples = []
        self.frames = []
        self.errors = []
        self.depth_status = []
        self.status = []
        self.bridge = CvBridge()
        self.saved = False
        self.create_subscription(LinkStates, '/link_states', self.on_links, 10)
        self.create_subscription(String, '/perception/passages', self.on_passages, 10)
        self.create_subscription(String, '/perception/status',
                                 lambda msg: self.status.append(json.loads(msg.data)), 10)
        self.create_subscription(String, '/perception/depth/status',
                                 lambda msg: self.depth_status.append(json.loads(msg.data)), 10)
        self.create_subscription(Image, '/perception/debug/image', self.on_debug, qos_profile_sensor_data)

    def on_links(self, msg):
        names = [i for i, name in enumerate(msg.name) if name == 'iris_imav::zed_mini_link']
        if not names:
            return
        pose = msg.pose[names[0]]
        p, q = pose.position, pose.orientation
        self.camera = transform_matrix((p.x, p.y, p.z), (q.x, q.y, q.z, q.w))
        self.camera_samples.append((self.camera[1].copy(), np.array([q.x, q.y, q.z, q.w])))

    def on_passages(self, msg):
        data = json.loads(msg.data)
        self.frames.append((time.monotonic(), data))
        if self.camera is None:
            return
        rotation, translation = self.camera
        for passage in data['passages']:
            x, y, z = passage['center_camera']
            # Optical +Z forward, +X right, +Y down. Left lens is +31.5 mm
            # from the physical stereo-link center along body Y.
            world = rotation @ np.array([z, -x+.0315, -y])+translation
            kind = passage.get('class', 'blue')
            same = [key for key in self.truth if key[0] == kind]
            if not same:
                continue
            name = min(same, key=lambda key: np.linalg.norm(world-self.truth[key]))
            error = float(np.linalg.norm(world-self.truth[name]))
            nx, ny, nz = passage['normal_camera']
            normal = rotation @ np.array([nz, -nx, -ny])
            angle = math.degrees(math.acos(float(np.clip(abs(normal[0]), 0, 1))))
            self.errors.append({'target': '/'.join(name), 'class': kind, 'error_m': error,
                                'normal_error_deg': angle, 'world_center': world.tolist(),
                                'distance_m': passage['distance_m'], 'state': passage['state'],
                                'id': passage['id'], 'depth_residual_m': passage['depth_residual_m']})

    def on_debug(self, msg):
        if not self.saved and self.errors:
            cv2.imwrite(str(self.output/'window_debug.png'), self.bridge.imgmsg_to_cv2(msg, 'bgr8'))
            self.saved = True

    def report(self, duration):
        centers = [v[0] for v in self.camera_samples]
        motion = max((float(np.linalg.norm(p-centers[0])) for p in centers), default=None)
        orientations = [v[1] for v in self.camera_samples]
        rotation = max((math.degrees(2*math.acos(float(np.clip(abs(q@orientations[0]), 0, 1))))
                        for q in orientations), default=None)
        errors = [e['error_m'] for e in self.errors]
        healthy_depth = [s for s in self.depth_status if s.get('state') == 'OK']
        targets = {}
        for name in self.truth:
            key = '/'.join(name)
            rows = [e for e in self.errors if e['target'] == key]
            targets[key] = {'samples': len(rows),
                             'error_m_mean': statistics.mean(e['error_m'] for e in rows) if rows else None,
                             'depth_verified_ratio': sum(e['state'] == 'DEPTH_VERIFIED' for e in rows)/len(rows) if rows else None}
        rmse = math.sqrt(statistics.mean(e*e for e in errors)) if errors else None
        normal_error = statistics.mean(e['normal_error_deg'] for e in self.errors) if errors else None
        verified = [e for e in self.errors if e['state'] == 'DEPTH_VERIFIED']
        # O vao azul deixa (0.600-0.333)/2 = 0.1335 m por lado com o envelope
        # atual. Um erro de localizacao so e util se ficar bem abaixo disso:
        # o teto aqui e metade da folga por lado. O criterio anterior, 0.2 m,
        # era maior que a folga inteira e aprovou um erro de escala de 6%.
        criteria = {
            'samples': len(errors) >= 30,
            'camera_stationary': motion is not None and motion < .01,
            'camera_not_rotating': rotation is not None and rotation < 1.0,
            'translation_rmse_m': rmse is not None and rmse < .05,
            'normal_error_deg': normal_error is not None and normal_error < 5.,
            'depth_verified_ratio': bool(errors) and len(verified)/len(errors) >= .6,
        }
        failed = sorted(name for name, ok in criteria.items() if not ok)
        return {'verdict': 'PASS' if not failed else 'FAIL', 'failed_criteria': failed,
                'depth_verified_ratio': len(verified)/len(errors) if errors else None,
                'scope': 'stationary_pose_prototype',
                'duration_s': duration, 'frames': len(self.frames), 'detections': len(errors),
                'frame_hz': len(self.frames)/duration, 'camera_motion_m': motion,
                'camera_rotation_deg': rotation, 'targets': targets,
                'translation_rmse_m': rmse, 'normal_error_deg_mean': normal_error,
                'depth_processing_ms_mean': statistics.mean(s['processing_ms'] for s in healthy_depth) if healthy_depth else None,
                'status_counts': {state: sum(s['state'] == state for s in self.status)
                                  for state in set(s['state'] for s in self.status)},
                'samples': self.errors}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run-dir', type=Path, required=True)
    parser.add_argument('--duration', type=float, default=30.)
    args = parser.parse_args()
    if not math.isfinite(args.duration) or args.duration <= 0:
        parser.error('duration must be finite and positive')
    root = Path(__file__).resolve().parents[1]
    if not (args.run_dir/'profile_resolved.yaml').is_file():
        parser.error('run-dir must contain the recorded profile')
    output = args.run_dir/'perception'
    output.mkdir(exist_ok=True)
    truth = window_truth(root/'src/imav_sim/models/imav2026_arena/model.sdf')
    if not truth:
        parser.error('no blue windows in the arena asset')
    rclpy.init()
    node = Probe(truth, output)
    start = time.monotonic()
    try:
        while time.monotonic()-start < args.duration:
            rclpy.spin_once(node, timeout_sec=.1)
        report = node.report(time.monotonic()-start)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    (output/'report.json').write_text(json.dumps(report, indent=2, allow_nan=False)+'\n')
    print(json.dumps({k: v for k, v in report.items() if k != 'samples'}, indent=2))
    print('report:', output/'report.json')
    return 0 if report['verdict'] == 'PASS' else 1


if __name__ == '__main__':
    raise SystemExit(main())
