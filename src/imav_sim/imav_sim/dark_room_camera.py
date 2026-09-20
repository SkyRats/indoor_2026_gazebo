"""Camera inferior dentro da sala escura, e o LED simulado do drone.

Entradas: `/down_cam/image_raw` + `/down_cam/camera_info` (Gazebo),
`/model_states` (verdade do Gazebo, confinada a este pacote) e
`/room_light/command` (std_msgs/Bool).
Saidas: `/down_cam/dark/image_raw` + `/down_cam/dark/camera_info` — a mesma
imagem com a iluminacao da sala refeita (`dark_room_scene`) — e
`/room_light/status`, o MESMO contrato do no de GPIO do drone real: aqui o
"LED" e so o estado que decide se a sala aparece.
Saude: sem pose recente do veiculo nada e publicado (imagem velha nao vira
imagem nova).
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
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Bool, String

from .dark_room_scene import inside, load_room, relight

SETTINGS = ('dark_gain', 'led_gain', 'reference_height', 'beam_half_angle_deg', 'noise_sigma')


class DarkRoomCamera(Node):
    def __init__(self):
        super().__init__('dark_room_camera_sim')
        self.settings = {}
        for name in SETTINGS:
            self.declare_parameter(name, rclpy.Parameter.Type.DOUBLE,
                                   ParameterDescriptor(read_only=True))
            self.settings[name] = self.get_parameter(name).value
        default_arena = Path(get_package_share_directory('imav_sim')) / \
            'models' / 'imav2026_arena' / 'model.sdf'
        self.declare_parameter('arena_model_path', str(default_arena),
                               ParameterDescriptor(read_only=True))
        self.room = load_room(self.get_parameter('arena_model_path').value)
        self.pose = None
        self.pose_at = -math.inf
        self.focal = None
        self.light_on = False
        self.rng = np.random.default_rng(2026)
        self.image_pub = self.create_publisher(Image, '/down_cam/dark/image_raw',
                                               qos_profile_sensor_data)
        self.info_pub = self.create_publisher(CameraInfo, '/down_cam/dark/camera_info',
                                              qos_profile_sensor_data)
        self.light_pub = self.create_publisher(String, '/room_light/status', 10)
        self.create_subscription(ModelStates, '/model_states', self.on_states,
                                 qos_profile_sensor_data)
        self.create_subscription(CameraInfo, '/down_cam/camera_info', self.on_info,
                                 qos_profile_sensor_data)
        self.create_subscription(Image, '/down_cam/image_raw', self.on_image,
                                 qos_profile_sensor_data)
        self.create_subscription(Bool, '/room_light/command', self.on_command, 10)
        self.create_timer(0.2, self.publish_light)

    def on_states(self, msg):
        for name, pose in zip(msg.name, msg.pose):
            if name == 'iris_imav' or name.endswith('::iris_imav'):
                self.pose = (pose.position.x, pose.position.y, pose.position.z)
                self.pose_at = time.monotonic()

    def on_info(self, msg):
        self.focal = float(msg.k[0])
        self.info_pub.publish(msg)

    def on_command(self, msg):
        self.light_on = bool(msg.data)

    def publish_light(self):
        now = self.get_clock().now().nanoseconds/1e9
        self.light_pub.publish(String(data=json.dumps(
            {'on': self.light_on, 'stamp': now, 'backend': 'sim'})))

    def on_image(self, msg):
        if (self.pose is None or self.focal is None
                or time.monotonic()-self.pose_at > 1.0 or msg.encoding not in ('rgb8', 'bgr8')):
            return
        image = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step//3, 3)[:, :msg.width]
        lit = relight(image, inside(self.room, self.pose[0], self.pose[1]), self.light_on,
                      self.focal, self.pose[2], self.settings, self.rng)
        out = Image()
        out.header = msg.header
        out.height, out.width = msg.height, msg.width
        out.encoding, out.is_bigendian, out.step = msg.encoding, msg.is_bigendian, msg.width*3
        out.data = np.ascontiguousarray(lit).tobytes()
        self.image_pub.publish(out)


def main():
    rclpy.init()
    node = DarkRoomCamera()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
