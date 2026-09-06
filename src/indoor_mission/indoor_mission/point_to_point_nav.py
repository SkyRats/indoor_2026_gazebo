"""Navegacao 2D em altitude fixa sobre o OccupancyGrid do RTAB-Map."""

import heapq
import math
import zlib

import cv2
import numpy as np
import rclpy
from ardupilot_msgs.msg import Status
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


AP_DDS_QOS = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
MAP_QOS = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)
ARDUCOPTER_MODE_GUIDED = 4


def clamp(value, limit):
    return max(-limit, min(limit, value))


def _neighbors(index, width, height):
    x, y = index
    for dx, dy, cost in (
        (-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
        (-1, -1, math.sqrt(2.0)), (1, -1, math.sqrt(2.0)),
        (-1, 1, math.sqrt(2.0)), (1, 1, math.sqrt(2.0)),
    ):
        nx, ny = x + dx, y + dy
        if 0 <= nx < width and 0 <= ny < height:
            yield (nx, ny), cost


def inflate_obstacles(data, width, height, threshold, unknown_blocked,
                      radius_cells):
    """Cria costmap binario e infla obstaculos em codigo nativo do OpenCV."""
    grid = np.asarray(data, dtype=np.int8).reshape((height, width))
    obstacles = grid >= threshold
    if unknown_blocked:
        obstacles |= grid < 0

    diameter = 2 * radius_cells + 1
    kernel = cv2.getStructuringElement(
        cv2.MORPH_ELLIPSE, (diameter, diameter))
    return cv2.dilate(obstacles.astype(np.uint8), kernel).astype(bool)


def astar(blocked, width, height, start, goal):
    """Retorna uma lista de celulas do inicio ao objetivo, ou [] se nao houver rota."""
    if isinstance(blocked, np.ndarray):
        def is_blocked(cell):
            return bool(blocked[cell[1], cell[0]])
    else:
        is_blocked = blocked.__contains__

    if is_blocked(start) or is_blocked(goal):
        return []
    queue = [(0.0, start)]
    cost = {start: 0.0}
    parent = {}

    while queue:
        _, current = heapq.heappop(queue)
        if current == goal:
            path = [current]
            while current != start:
                current = parent[current]
                path.append(current)
            return list(reversed(path))

        for nxt, step_cost in _neighbors(current, width, height):
            if is_blocked(nxt):
                continue
            # Nao corta diagonalmente o canto de dois obstaculos.
            if nxt[0] != current[0] and nxt[1] != current[1]:
                if (is_blocked((nxt[0], current[1])) or
                        is_blocked((current[0], nxt[1]))):
                    continue
            candidate = cost[current] + step_cost
            if candidate >= cost.get(nxt, float('inf')):
                continue
            cost[nxt] = candidate
            parent[nxt] = current
            heuristic = math.hypot(goal[0] - nxt[0], goal[1] - nxt[1])
            heapq.heappush(queue, (candidate + heuristic, nxt))
    return []


class PointToPointNav(Node):
    def __init__(self):
        super().__init__('point_to_point_nav')

        self.declare_parameter('goal_x', 4.0)
        self.declare_parameter('goal_y', 0.0)
        self.declare_parameter('flight_altitude', 1.5)
        self.declare_parameter('robot_radius', 0.45)
        self.declare_parameter('safety_margin', 0.20)
        self.declare_parameter('occupied_threshold', 50)
        self.declare_parameter('unknown_is_obstacle', True)
        self.declare_parameter('max_speed_xy', 0.45)
        self.declare_parameter('max_speed_z', 0.30)
        self.declare_parameter('kp_xy', 0.8)
        self.declare_parameter('kp_z', 0.6)
        self.declare_parameter('waypoint_tolerance', 0.20)
        self.declare_parameter('goal_tolerance', 0.25)
        self.declare_parameter('lookahead_distance', 0.55)
        self.pose = None
        self.status = None
        self.grid = None
        self.blocked = None
        self.map_signature = None
        self.path = []
        self.plan_required = True
        self.finished = False
        self.active = False

        self.create_subscription(
            PoseStamped, '/ap/pose/filtered', self._on_pose, AP_DDS_QOS)
        self.create_subscription(Status, '/ap/status', self._on_status, AP_DDS_QOS)
        self.create_subscription(OccupancyGrid, '/map', self._on_map, MAP_QOS)
        self.cmd_pub = self.create_publisher(TwistStamped, '/ap/cmd_vel', AP_DDS_QOS)
        self.path_pub = self.create_publisher(Path, '/point_to_point/path', 1)
        self.create_timer(0.1, self._control)
        self.get_logger().info(
            'Navegador iniciado; aguardando /map, /ap/pose/filtered e GUIDED armado.')

    def _on_pose(self, msg):
        self.pose = msg.pose

    def _on_status(self, msg):
        self.status = msg

    def _on_map(self, msg):
        signature = (
            msg.info.width,
            msg.info.height,
            msg.info.resolution,
            msg.info.origin.position.x,
            msg.info.origin.position.y,
            zlib.crc32(msg.data),
        )
        if signature == self.map_signature:
            return

        self.grid = msg
        self.map_signature = signature
        threshold = self.get_parameter('occupied_threshold').value
        unknown_blocked = self.get_parameter('unknown_is_obstacle').value
        radius = (self.get_parameter('robot_radius').value +
                  self.get_parameter('safety_margin').value)
        cells = int(math.ceil(radius / msg.info.resolution))
        self.blocked = inflate_obstacles(
            msg.data, msg.info.width, msg.info.height,
            threshold, unknown_blocked, cells)

        # Um mapa alterado so exige novo A* se nao ha rota ou se a rota atual
        # passou a tocar a costmap inflada. Mudancas distantes sao ignoradas.
        self.plan_required = not self.path or any(
            self._cell_blocked(self._world_to_cell(x, y))
            for x, y in self.path
        )

    def _world_to_cell(self, x, y):
        info = self.grid.info
        origin = info.origin
        yaw = 2.0 * math.atan2(origin.orientation.z, origin.orientation.w)
        dx, dy = x - origin.position.x, y - origin.position.y
        local_x = math.cos(yaw) * dx + math.sin(yaw) * dy
        local_y = -math.sin(yaw) * dx + math.cos(yaw) * dy
        return (int(math.floor(local_x / info.resolution)),
                int(math.floor(local_y / info.resolution)))

    def _cell_to_world(self, cell):
        info = self.grid.info
        origin = info.origin
        yaw = 2.0 * math.atan2(origin.orientation.z, origin.orientation.w)
        lx = (cell[0] + 0.5) * info.resolution
        ly = (cell[1] + 0.5) * info.resolution
        return (origin.position.x + math.cos(yaw) * lx - math.sin(yaw) * ly,
                origin.position.y + math.sin(yaw) * lx + math.cos(yaw) * ly)

    def _inside(self, cell):
        return (0 <= cell[0] < self.grid.info.width and
                0 <= cell[1] < self.grid.info.height)

    def _cell_blocked(self, cell):
        return (not self._inside(cell) or
                bool(self.blocked[cell[1], cell[0]]))

    def _plan(self):
        p = self.pose.position
        goal = (self.get_parameter('goal_x').value,
                self.get_parameter('goal_y').value)
        start_cell = self._world_to_cell(p.x, p.y)
        goal_cell = self._world_to_cell(*goal)
        if not self._inside(start_cell) or not self._inside(goal_cell):
            self.get_logger().error(
                f'Inicio {start_cell} ou destino {goal_cell} fora do mapa.',
                throttle_duration_sec=5.0)
            self.path = []
            return

        # A inflacao pode cobrir a celula atual; libera somente o ponto de partida.
        blocked = self.blocked.copy()
        blocked[start_cell[1], start_cell[0]] = False
        cell_path = astar(
            blocked, self.grid.info.width, self.grid.info.height,
            start_cell, goal_cell)
        self.path = [self._cell_to_world(cell) for cell in cell_path]
        self.plan_required = False
        if not self.path:
            self.get_logger().warn('Nenhuma rota livre encontrada; drone parado.',
                                   throttle_duration_sec=3.0)
            return
        self._publish_path()

    def _publish_path(self):
        msg = Path()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.grid.header.frame_id or 'map'
        altitude = self.get_parameter('flight_altitude').value
        for x, y in self.path:
            pose = PoseStamped()
            pose.header = msg.header
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.position.z = altitude
            pose.pose.orientation.w = 1.0
            msg.poses.append(pose)
        self.path_pub.publish(msg)

    def _armed_and_guided(self):
        return (self.status is not None and self.status.armed and
                self.status.mode == ARDUCOPTER_MODE_GUIDED)

    def _control(self):
        if self.pose is None or self.grid is None:
            return
        if not self._armed_and_guided():
            self.active = False
            return
        if not self.active:
            self.active = True
            self.finished = False
            self.plan_required = True
            self.get_logger().info('GUIDED armado; navegacao iniciada.')

        goal = (self.get_parameter('goal_x').value,
                self.get_parameter('goal_y').value)
        p = self.pose.position
        if math.hypot(goal[0] - p.x, goal[1] - p.y) <= self.get_parameter('goal_tolerance').value:
            self._send_velocity(0.0, 0.0, 0.0)
            if not self.finished:
                self.finished = True
                self.get_logger().info('Destino alcancado.')
            return
        if self.plan_required:
            self._plan()
        if not self.path:
            self._send_velocity(0.0, 0.0, 0.0)
            return

        nearest = min(
            range(len(self.path)),
            key=lambda index: math.hypot(
                self.path[index][0] - p.x, self.path[index][1] - p.y),
        )
        self.path = self.path[nearest:]
        lookahead = self.get_parameter('lookahead_distance').value
        target = self.path[-1]
        for waypoint in self.path:
            if math.hypot(waypoint[0] - p.x, waypoint[1] - p.y) >= lookahead:
                target = waypoint
                break

        kp_xy = self.get_parameter('kp_xy').value
        max_xy = self.get_parameter('max_speed_xy').value
        altitude = self.get_parameter('flight_altitude').value
        vx = clamp(kp_xy * (target[0] - p.x), max_xy)
        vy = clamp(kp_xy * (target[1] - p.y), max_xy)
        vz = clamp(self.get_parameter('kp_z').value * (altitude - p.z),
                   self.get_parameter('max_speed_z').value)
        self._send_velocity(vx, vy, vz)

    def _send_velocity(self, vx, vy, vz):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.twist.linear.x = vx
        msg.twist.linear.y = vy
        msg.twist.linear.z = vz
        self.cmd_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = PointToPointNav()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
