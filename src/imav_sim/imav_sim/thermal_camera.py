"""Camera termica radiometrica simulada, montada sob o drone.

Entrada: ``/model_states`` (verdade do Gazebo, confinada a este pacote).
Saidas: ``/thermal/image_raw`` em ``32FC1`` Celsius,
``/thermal/camera_info`` e ``/thermal/status``.
Saude: ``OK`` requer pose recente do drone; sem ela o watchdog publica
``STALE`` e nenhuma imagem artificialmente fresca e produzida.
"""
import json
import math
import time
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from gazebo_msgs.msg import ModelStates
import numpy as np
import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

from .thermal_scene import intrinsics, load_hotboxes, render


FRAME = 'thermal_cam_optical_frame'


def _pose(message):
    p, q = message.position, message.orientation
    return ((p.x, p.y, p.z), (q.x, q.y, q.z, q.w))


def _model_pose(msg, wanted):
    for name, pose in zip(msg.name, msg.pose):
        if name == wanted or name.endswith('::'+wanted):
            return _pose(pose)
    return None


def _first_model_pose(msg, names):
    for name in names:
        pose = _model_pose(msg, name)
        if pose is not None:
            return pose
    return None


class ThermalCameraNode(Node):
    def __init__(self):
        super().__init__('thermal_camera_sim')
        self.cfg = {}
        for name, kind in (
                ('thermal_camera_width', rclpy.Parameter.Type.INTEGER),
                ('thermal_camera_height', rclpy.Parameter.Type.INTEGER),
                ('thermal_camera_hz', rclpy.Parameter.Type.DOUBLE),
                ('thermal_camera_fov', rclpy.Parameter.Type.DOUBLE)):
            self.declare_parameter(
                name, kind, ParameterDescriptor(read_only=True))
            self.cfg[name] = self.get_parameter(name).value
        # A arena e gerada por execucao (imav_sim.arena_builder); o caminho
        # vem de sim.launch.py como parametro. O default (modelo do
        # pacote-share) so serve fora de um run composto por sim.launch.py.
        default_arena = Path(get_package_share_directory('imav_sim')) / \
            'models' / 'imav2026_arena' / 'model.sdf'
        self.declare_parameter(
            'arena_model_path', str(default_arena),
            ParameterDescriptor(read_only=True))
        arena = Path(self.get_parameter('arena_model_path').value)
        self.boxes = load_hotboxes(arena)
        self.vehicle_pose = None
        self.arena_pose = None
        self.last_states = -math.inf
        self.rng = np.random.default_rng(2026)
        self.image_pub = self.create_publisher(
            Image, '/thermal/image_raw', qos_profile_sensor_data)
        self.info_pub = self.create_publisher(
            CameraInfo, '/thermal/camera_info', qos_profile_sensor_data)
        self.status_pub = self.create_publisher(
            String, '/thermal/status', 10)
        self.create_subscription(
            ModelStates, '/model_states', self.on_states,
            qos_profile_sensor_data)
        self.wall = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(
            1.0/self.cfg['thermal_camera_hz'], self.publish_frame)
        self.create_timer(0.5, self.watchdog, clock=self.wall)

    def on_states(self, msg):
        vehicle = _model_pose(msg, 'iris_imav')
        if vehicle is None:
            return
        self.vehicle_pose = vehicle
        # O include do world chama a instancia de ``arena``; aceitar tambem o
        # nome do modelo torna o backend utilizavel em mundos de bancada.
        self.arena_pose = _first_model_pose(
            msg, ('arena', 'imav2026_arena'))
        self.last_states = time.monotonic()

    def watchdog(self):
        if time.monotonic()-self.last_states > 1.0:
            self.status_pub.publish(
                String(data=json.dumps({'state': 'STALE'})))

    def publish_frame(self):
        if (self.vehicle_pose is None
                or time.monotonic()-self.last_states > 1.0):
            return
        width = self.cfg['thermal_camera_width']
        height = self.cfg['thermal_camera_height']
        boxes = self.boxes if self.arena_pose is not None else ()
        arena_pose = self.arena_pose or (
            (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))
        image, visible = render(
            boxes, self.vehicle_pose, arena_pose, width, height,
            self.cfg['thermal_camera_fov'], self.rng)
        stamp = self.get_clock().now().to_msg()
        msg = Image()
        msg.header.stamp = stamp
        msg.header.frame_id = FRAME
        msg.height, msg.width = height, width
        msg.encoding = '32FC1'
        msg.is_bigendian = False
        msg.step = width*4
        msg.data = image.astype('<f4', copy=False).tobytes()
        info = CameraInfo()
        info.header = msg.header
        info.height, info.width = height, width
        k = intrinsics(width, height, self.cfg['thermal_camera_fov'])
        info.k = [float(value) for value in k.ravel()]
        info.p = [float(k[0, 0]), 0.0, float(k[0, 2]), 0.0,
                  0.0, float(k[1, 1]), float(k[1, 2]), 0.0,
                  0.0, 0.0, 1.0, 0.0]
        info.distortion_model = 'plumb_bob'
        info.d = [0.0]*5
        self.image_pub.publish(msg)
        self.info_pub.publish(info)
        self.status_pub.publish(String(data=json.dumps({
            'state': 'OK', 'stamp': stamp.sec+stamp.nanosec*1e-9,
            'visible_boxes': visible, 'encoding': '32FC1_Celsius'})))


def main(args=None):
    rclpy.init(args=args)
    node = ThermalCameraNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
