"""ROS adapters for the command chain. No arming or mode switching."""
import json
import math
import time
import rclpy
from rclpy.serialization import deserialize_message
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rcl_interfaces.msg import ParameterDescriptor, FloatingPointRange
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan, Range, Image
from rosgraph_msgs.msg import Clock as ClockMessage
from std_msgs.msg import String
from ardupilot_msgs.msg import Status
from tf2_ros import Buffer, TransformListener
from tf2_msgs.msg import TFMessage
from imav_autonomy.vehicle.contracts import PRIORITIES, select, decode
from imav_autonomy.safety.braking_model import stopping_distance
from imav_autonomy.safety.temporal_obstacle_filter import TemporalObstacleFilter


HEALTH_RELIABLE_TOPICS = frozenset({
    '/autonomy/cmd_selected',
    '/autonomy/cmd_safe',
    '/ap/tf',
    '/localization/status',
    '/localization/external_nav_status',
})
HEALTH_SENSOR_CALLBACK_TOPICS = frozenset({
    '/clock',
    '/scan',
    '/range/down',
    '/zed_mini/left/image_raw',
    '/zed_mini/right/image_raw',
    '/down_cam/image_raw',
})
HEALTH_RELIABLE_QOS = QoSProfile(
    depth=10, reliability=ReliabilityPolicy.RELIABLE)


def stamp_seconds(stamp):
    return stamp.sec + stamp.nanosec / 1e9


def finite_odom(msg, max_covariance):
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    values = [p.x, p.y, p.z, q.x, q.y, q.z, q.w, *msg.pose.covariance,
              msg.twist.twist.linear.x, msg.twist.twist.linear.y, msg.twist.twist.linear.z]
    return (all(math.isfinite(x) for x in values)
            and abs(sum(x*x for x in [q.x,q.y,q.z,q.w])-1) < 0.02
            and all(0 <= msg.pose.covariance[i] <= max_covariance for i in [0,7,14]))


class Base(Node):
    def __init__(self, name, parameters):
        super().__init__(name)
        self.settings = {}
        for key in parameters:
            self.declare_parameter(key, rclpy.Parameter.Type.DOUBLE,
                ParameterDescriptor(read_only=True, description='Versioned profile; see docs/configuration.md',
                    floating_point_range=[FloatingPointRange(from_value=0.0,to_value=100000.0,step=0.0)]))
            self.settings[key] = self.get_parameter(key).value
            if not math.isfinite(self.settings[key]):
                raise ValueError('non-finite parameter: '+key)
        self.wall = Clock(clock_type=ClockType.STEADY_TIME)
        self.state = 'HOLD'
        self.health_received = -math.inf
        self.create_subscription(String, '/autonomy/state', self.on_state, 10)

    def on_state(self, msg):
        self.state = msg.data
        self.health_received = time.monotonic()

    def healthy(self):
        return self.state == 'NOMINAL' and time.monotonic()-self.health_received < 0.5

    def now(self):
        return self.get_clock().now().nanoseconds/1e9

    def tick(self, callback, callback_group=None):
        self.create_timer(
            0.05, callback, clock=self.wall, callback_group=callback_group)

    def zero(self):
        msg = TwistStamped()
        msg.header.frame_id = 'base_link'
        msg.header.stamp = self.get_clock().now().to_msg()
        return msg

    def envelope(self):
        return {'source':'emergency','stamp':self.now(),'ttl':0.1,'priority':100,
                'frame':'base_link','mode':'velocity','velocity':[0.0,0.0,0.0,0.0]}

    def proposal(self, msg, received, timeout):
        if msg is None:
            return None
        try:
            raw = json.loads(msg.data)
            p = decode(msg.data,raw['source'],self.now(),timeout)
            if time.monotonic()-received >= min(timeout,p['ttl']):
                return None
            return p
        except (ValueError,TypeError,KeyError):
            return None


class CommandArbiter(Base):
    def __init__(self):
        super().__init__('command_arbiter', ['max_ttl'])
        self.proposals = {}
        self.received = {}
        for source in PRIORITIES:
            self.create_subscription(String, '/autonomy/proposals/'+source,
                lambda msg, s=source: self.receive(s,msg.data), 10)
        self.pub = self.create_publisher(String, '/autonomy/cmd_selected', 10)
        self.tick(self.update)

    def receive(self, source, raw):
        self.proposals[source] = raw
        self.received[source] = time.monotonic()

    def update(self):
        p = select({s:raw for s,raw in self.proposals.items()
                    if time.monotonic()-self.received[s] < self.settings['max_ttl']},
                   self.now(), self.settings['max_ttl'])
        self.pub.publish(String(data=json.dumps(p if p and self.healthy() else self.envelope())))


class SafetyShield(Base):
    def __init__(self):
        super().__init__('safety_shield', ['timeout','max_speed','max_yaw_rate','deceleration',
                                           'latency','margin','radius','persistence'])
        self.command = None
        self.command_received = self.scan_received = self.odom_received = -math.inf
        self.scan_stamp = -math.inf
        self.distance = 0.0
        self.speed = math.inf
        self.filter = TemporalObstacleFilter(self.settings['persistence'])
        self.create_subscription(String,'/autonomy/cmd_selected',self.on_command,10)
        self.create_subscription(LaserScan,'/scan',self.on_scan,qos_profile_sensor_data)
        self.create_subscription(Odometry,'/localization/odom',self.on_odom,qos_profile_sensor_data)
        self.pub = self.create_publisher(String,'/autonomy/cmd_safe',10)
        self.tick(self.update)

    def on_command(self,msg):
        self.command,self.command_received = msg,time.monotonic()

    def on_scan(self,msg):
        values = list(msg.ranges)
        if (not values or msg.header.frame_id != 'lidar_link'
                or any(math.isnan(x) or x < msg.range_min for x in values)):
            self.distance = 0.0
            return
        self.scan_stamp = stamp_seconds(msg.header.stamp)
        self.scan_received = time.monotonic()
        self.distance = self.filter.update(min(values),self.scan_received)

    def on_odom(self,msg):
        if finite_odom(msg,1.0):
            v = msg.twist.twist.linear
            self.speed = math.sqrt(v.x*v.x+v.y*v.y+v.z*v.z)
            self.odom_received = time.monotonic()

    def update(self):
        out = self.envelope()
        t = self.settings['timeout']
        p = self.proposal(self.command,self.command_received,t)
        if (p and self.healthy() and time.monotonic()-self.scan_received < t
                and time.monotonic()-self.odom_received < t
                and 0 <= self.now()-self.scan_stamp < t):
            vx,vy,vz,yaw = p['velocity']
            speed = max(self.speed,math.hypot(vx,vy))
            stop = stopping_distance(speed,self.settings['latency'],self.settings['deceleration'],self.settings['margin'])
            if (self.distance > stop+self.settings['radius'] and math.hypot(vx,vy) <= self.settings['max_speed']
                    and vz == 0.0 and abs(yaw) <= self.settings['max_yaw_rate']):
                out = p
        self.pub.publish(String(data=json.dumps(out)))


class VehicleCommandBridge(Base):
    def __init__(self):
        super().__init__('vehicle_command_bridge',['timeout','max_speed','max_yaw_rate'])
        self.command = None
        self.received = -math.inf
        self.pub = self.create_publisher(TwistStamped,'/ap/cmd_vel',qos_profile_sensor_data)
        self.create_subscription(String,'/autonomy/cmd_safe',self.receive,10)
        self.tick(self.update)

    def receive(self,msg):
        self.command,self.received = msg,time.monotonic()

    def update(self):
        out = self.zero()
        p = self.proposal(self.command,self.received,self.settings['timeout'])
        if p and self.healthy() and self.count_publishers('/ap/cmd_vel') == 1:
            vx,vy,vz,yaw = p['velocity']
            if math.hypot(vx,vy) <= self.settings['max_speed'] and vz == 0.0 and abs(yaw) <= self.settings['max_yaw_rate']:
                # ROS clock and the monotonic reception bound both enforce the original TTL.
                out.twist.linear.x,out.twist.linear.y,out.twist.linear.z,out.twist.angular.z = vx,vy,vz,yaw
        self.pub.publish(out)


class HealthSupervisor(Base):
    def __init__(self):
        super().__init__('health_supervisor',['timeout','degraded_covariance','max_covariance'])
        self.seen = {}
        self.status = None
        self.odom = None
        self.localization_status = None
        self.external_nav_status = None
        self.last_clock = None
        # Imagens e LaserScan exigem desserializacao pesada. Em um executor de
        # uma thread, essa fila atrasava /ap/tf por mais de um segundo e criava
        # pulsos falsos de HOLD apesar de o bridge continuar NOMINAL a 30 Hz.
        self.sensor_callbacks = MutuallyExclusiveCallbackGroup()
        self.critical_callbacks = MutuallyExclusiveCallbackGroup()
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer,self)
        self.reported = -math.inf
        self.state_pub = self.create_publisher(String,'/autonomy/state',10)
        self.pub = self.create_publisher(String,'/autonomy/health',10)
        topics = {'/clock':ClockMessage,'/ap/status':Status,'/scan':LaserScan,
            '/range/down':Range,'/zed_mini/left/image_raw':Image,
            '/zed_mini/right/image_raw':Image,'/down_cam/image_raw':Image,
            '/localization/odom':Odometry,'/autonomy/cmd_selected':String,
            '/autonomy/cmd_safe':String, '/ap/tf':TFMessage,
            '/localization/status':String,
            '/localization/external_nav_status':String,
            '/ap/cmd_vel':TwistStamped}
        if not self.get_parameter('use_sim_time').value:
            topics.pop('/clock')
        self.last_stamps = {}
        for topic,typ in topics.items():
            if topic == '/ap/status':
                # AP_DDS occasionally emits a Status sample whose dynamic
                # failsafe sequence cannot be converted by rclpy Humble. A
                # normal subscription lets that exception escape from the
                # executor and kills the safety supervisor. Taking serialized
                # bytes keeps the failure contained and observable.
                self.create_subscription(
                    typ, topic, self.observe_ap_status_raw,
                    qos_profile_sensor_data, raw=True,
                    callback_group=self.critical_callbacks)
            else:
                qos = (HEALTH_RELIABLE_QOS if topic in HEALTH_RELIABLE_TOPICS
                       else qos_profile_sensor_data)
                callback_group = (
                    self.sensor_callbacks
                    if topic in HEALTH_SENSOR_CALLBACK_TOPICS
                    else self.critical_callbacks)
                self.create_subscription(
                    typ, topic, lambda msg,t=topic:self.observe(t,msg),
                    qos, callback_group=callback_group)
        self.required = list(topics)
        self.tick(self.update, callback_group=self.critical_callbacks)

    def observe_ap_status_raw(self, raw):
        try:
            msg = deserialize_message(raw, Status)
        except (RuntimeError, TypeError, ValueError) as error:
            self.seen.pop('/ap/status', None)
            self.get_logger().error(
                f'/ap/status invalido recebido de AP_DDS: {error}')
            return
        self.observe('/ap/status', msg)

    def observe(self,topic,msg):
        if topic == '/clock':
            stamp = stamp_seconds(msg.clock)
            if self.last_clock is not None and stamp <= self.last_clock:
                return
            self.last_clock = stamp
        elif hasattr(msg,'header'):
            stamp = stamp_seconds(msg.header.stamp)
            if stamp <= self.last_stamps.get(topic,-math.inf):
                return  # Repetition does not refresh freshness, nor erase a still-valid sample.
            if not -0.05 <= self.now()-stamp < self.settings['timeout']:
                return
            self.last_stamps[topic] = stamp
        if topic == '/ap/tf':
            # O bridge aceita ate 50 ms de diferenca futura entre relogios,
            # como os demais topicos stamped. Um unico TF ligeiramente futuro
            # nao pode apagar uma amostra anterior ainda fresca e criar um
            # pulso falso de HOLD; ele apenas nao renova a validade.
            if not msg.transforms:
                return
            age = self.now()-stamp_seconds(msg.transforms[0].header.stamp)
            if not -0.05 <= age < self.settings['timeout']:
                return
        if topic in ('/localization/status', '/localization/external_nav_status'):
            try:
                payload = json.loads(msg.data)
                if topic == '/localization/status':
                    self.localization_status = payload
                else:
                    self.external_nav_status = payload
                if not payload['valid']:
                    self.seen.pop(topic,None)
                    return
            except (ValueError, TypeError, KeyError):
                return
        if topic == '/ap/status':
            self.status = msg
        if topic == '/localization/odom':
            if not finite_odom(msg,self.settings['max_covariance']):
                self.seen.pop(topic,None)
                return
            self.odom = msg
        if topic == '/scan' and (not msg.ranges or any(math.isnan(x) or x < msg.range_min for x in msg.ranges)):
            return
        if topic == '/range/down' and not (math.isfinite(msg.range) and msg.min_range <= msg.range <= msg.max_range):
            self.seen.pop(topic,None)
            return
        self.seen[topic] = time.monotonic()

    def update(self):
        missing = [t for t in self.required if time.monotonic()-self.seen.get(t,-math.inf) > self.settings['timeout']]
        names = self.get_node_names()
        duplicates = sorted({n for n in names if names.count(n)>1})
        unique = self.count_publishers('/ap/cmd_vel') == 1
        tf_valid = bool(self.buffer.can_transform('odom','base_link',rclpy.time.Time()))
        if tf_valid:
            tf = self.buffer.lookup_transform('odom','base_link',rclpy.time.Time())
            tf_valid = -0.05 <= self.now()-stamp_seconds(tf.header.stamp) < self.settings['timeout']
        state = 'NOMINAL'
        if missing or not tf_valid or not unique or duplicates:
            state = 'HOLD'
        elif self.odom and max(self.odom.pose.covariance[i] for i in [0,7,14]) > self.settings['degraded_covariance']:
            state = 'DEGRADED'
        if self.external_nav_status and self.external_nav_status.get('state') == 'HOLD':
            state = 'HOLD'
        elif self.external_nav_status and self.external_nav_status.get('state') == 'DEGRADED' and state == 'NOMINAL':
            state = 'DEGRADED'
        if self.status is not None and len(self.status.failsafe) > 0:
            state = 'EMERGENCY'
        self.state_pub.publish(String(data=state))
        report = {'state':state,'missing':missing,'tf':tf_valid,'command_publishers':self.count_publishers('/ap/cmd_vel'),
                  'duplicates':duplicates,'wall_time':time.time()}
        if self.localization_status:
            report['localization'] = {
                'state': self.localization_status.get('tracking_state'),
                'reason': self.localization_status.get('reason'),
                'frequency_hz': self.localization_status.get('frequency_hz'),
                'latency_ms': self.localization_status.get('latency_ms'),
            }
        if self.external_nav_status:
            report['external_nav'] = {
                'state': self.external_nav_status.get('state'),
                'reason': self.external_nav_status.get('reason'),
            }
        self.pub.publish(String(data=json.dumps(report)))
        # Repete o motivo a cada 5 s enquanto nao esta NOMINAL: uma pilha que
        # nasce em HOLD e nunca muda de estado nao logaria nada, e o operador
        # ficaria sem saber qual topico esta faltando.
        if state != self.state or (state != 'NOMINAL'
                                   and time.monotonic()-self.reported > 5.0):
            self.reported = time.monotonic()
            self.get_logger().warning(json.dumps(report))
        self.state = state


def run(cls,args=None,executor_threads=1):
    rclpy.init(args=args)
    node = cls()
    executor = (MultiThreadedExecutor(num_threads=executor_threads)
                if executor_threads > 1 else None)
    try:
        rclpy.spin(node,executor=executor)
    except KeyboardInterrupt:
        pass
    except (RuntimeError,ExternalShutdownException):
        # Corrida de desligamento: o executor tenta tomar uma mensagem depois
        # que o contexto caiu. Se o contexto ainda esta de pe, o erro e real.
        if rclpy.ok():
            raise
    finally:
        if isinstance(node, VehicleCommandBridge) and rclpy.ok():
            node.pub.publish(node.zero())
        if executor is not None:
            executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
