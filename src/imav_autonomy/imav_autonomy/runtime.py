"""ROS adapters for the command chain. No arming or mode switching."""
import json
import math
import time
import numpy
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
from sensor_msgs.msg import CameraInfo, LaserScan, Range, Image
from rosgraph_msgs.msg import Clock as ClockMessage
from std_msgs.msg import String
from ardupilot_msgs.msg import Status
from tf2_ros import Buffer, TransformListener
from tf2_msgs.msg import TFMessage
from imav_autonomy.vehicle.contracts import PRIORITIES, select, decode
from imav_autonomy.safety.braking_model import stopping_distance
from imav_autonomy.safety.corridor import clearance as corridor_clearance, scan_points, scan_readable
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
#: Subconjunto de HEALTH_SENSOR_CALLBACK_TOPICS que carrega sensor_msgs/Image.
#: health_supervisor le so o header dessas (ver header_stamp_from_raw); nao
#: precisa da imagem inteira para saber se o topico esta fresco.
HEALTH_IMAGE_TOPICS = frozenset({
    '/zed_mini/left/image_raw',
    '/zed_mini/right/image_raw',
    '/down_cam/image_raw',
})
HEALTH_RELIABLE_QOS = QoSProfile(
    depth=10, reliability=ReliabilityPolicy.RELIABLE)


def stamp_seconds(stamp):
    return stamp.sec + stamp.nanosec / 1e9


def header_stamp_from_raw(raw):
    """Timestamp de um sensor_msgs/Image serializado, sem desserializar a imagem.

    Layout CDR (ROS 2, encapsulamento padrao little-endian) de
    sensor_msgs/Image: 4 bytes de cabecalho de encapsulacao (00 01 00 00),
    depois std_msgs/Header com stamp.sec int32 LE nos bytes 4-8 e
    stamp.nanosec uint32 LE nos bytes 8-12. health_supervisor desserializava
    tres fluxos de imagem 640x480 a ~75 Hz so para ler isso: 56% de CPU
    medido em 14/set/2026.

    Cai para deserialize_message se a encapsulacao nao for a CDR_LE
    esperada, e devolve None se nem isso funcionar. Nunca deixa excecao
    escapar: leitura ruim nao pode derrubar quem protege (invariante 3).
    """
    if len(raw) >= 12 and raw[0:2] == b'\x00\x01':
        sec = int.from_bytes(raw[4:8], 'little', signed=True)
        nanosec = int.from_bytes(raw[8:12], 'little', signed=False)
        return sec + nanosec / 1e9
    try:
        msg = deserialize_message(raw, Image)
    except (RuntimeError, TypeError, ValueError):
        return None
    return stamp_seconds(msg.header.stamp)


def guarded_subscription(node, kind, topic, callback, qos, **extra):
    """Assina tomando os bytes e desserializando com rede de protecao.

    Uma amostra que o rclpy do Humble nao consegue converter levanta
    `RuntimeError` **dentro do executor**, e isso mata o processo inteiro. O
    projeto ja tinha decidido isso para `/ap/status`; `/scan` precisa do
    mesmo, e por um motivo pior.

    Medido em voo, duas vezes: uma amostra malformada de `/scan` derrubou
    `safety_shield`, `health_supervisor` e `bar_cross` no mesmo instante —
    exatamente os tres nos que a assinam. O `command_arbiter` e o
    `vehicle_command_bridge`, que nao assinam, sobreviveram. Com o escudo
    morto o veiculo ficou sem veto nenhum em pleno voo.

    Descartar a amostra ruim e o comportamento certo: o consumidor ja trata
    ausencia de leitura como condicao desconhecida, que e insegura por
    definicao (invariante 3). O que nao pode e a leitura ruim derrubar quem
    protege.
    """
    def receive(raw):
        try:
            callback(deserialize_message(raw, kind))
        except (RuntimeError, TypeError, ValueError):
            return
    return node.create_subscription(kind, topic, receive, qos, raw=True, **extra)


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
                    # Faixa generica: a faixa real de cada parametro e a do
                    # config/schema.yaml, validada ao resolver o perfil. Negativos
                    # existem (tube_pass.recentre_offset, hotbox_seek.circle_lateral_m).
                    floating_point_range=[FloatingPointRange(from_value=-100000.0,to_value=100000.0,step=0.0)]))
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

    def dormant(self, received):
        """A cadeia so assume autoridade depois da primeira entrada real.

        Antes disso quem voa e o autopiloto, e um fluxo de zeros daqui
        cancelaria a decolagem dele: em GUIDED, um setpoint de velocidade tira
        o ArduPilot do sub-modo de takeoff. Medido — takeoff aceito, veiculo
        parado a 0.133 m com /ap/cmd_vel a 20 Hz de zeros.

        Depois da primeira entrada o fluxo nao para mais, e zero volta a
        significar pare. A regra vale igual nos tres estagios.
        """
        return received == -math.inf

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
        if not self.received:
            return
        p = select({s:raw for s,raw in self.proposals.items()
                    if time.monotonic()-self.received[s] < self.settings['max_ttl']},
                   self.now(), self.settings['max_ttl'])
        self.pub.publish(String(data=json.dumps(p if p and self.healthy() else self.envelope())))


class SafetyShield(Base):
    def __init__(self):
        super().__init__('safety_shield', ['timeout','max_speed','max_yaw_rate','deceleration',
                                           'latency','margin','radius','persistence',
                                           'max_climb_rate','max_altitude','self_radius'])
        self.command = None
        self.command_received = self.scan_received = self.odom_received = -math.inf
        self.scan_stamp = -math.inf
        self.distance = 0.0
        self.points = None
        self.height = None
        self.height_received = -math.inf
        self.altitude = None
        self.speed = math.inf
        self.filter = TemporalObstacleFilter(self.settings['persistence'])
        self.create_subscription(String,'/autonomy/cmd_selected',self.on_command,10)
        guarded_subscription(self,LaserScan,'/scan',self.on_scan,qos_profile_sensor_data)
        self.create_subscription(Odometry,'/localization/odom',self.on_odom,qos_profile_sensor_data)
        self.create_subscription(Range,'/range/down',self.on_range,qos_profile_sensor_data)
        self.pub = self.create_publisher(String,'/autonomy/cmd_safe',10)
        # Por que o escudo fez o que fez, a cada tick: no run 20260913T203850
        # 56% dos comandos viraram envelope e so se deduziu de fora, cruzando
        # o chain_delivery com o que mudara (raio do corredor a 0.17 arrastando
        # o filtro de ecos proprios), que era o anel da propria fuselagem.
        self.diag = self.create_publisher(String,'/autonomy/shield/status',10)
        self.tick(self.update)

    def on_command(self,msg):
        self.command,self.command_received = msg,time.monotonic()

    def on_scan(self,msg):
        # Raio a raio, a mesma leitura do `bar_cross` (`safety/corridor.py`):
        # eco no minimo do sensor e retorno invalido, e eco dentro da propria
        # fuselagem (`self_radius`) e o veiculo, nao obstaculo a 0.10 m. O raio
        # da fuselagem e do veiculo, nao do corredor: quando o corredor caiu
        # para 0.17 (quadro de tubos) e o filtro o seguia, os ecos proprios de
        # 0.17-0.19 m entraram no corredor e vetaram 56% dos comandos (run
        # 20260913T203850).
        self.points = scan_points(msg, self.settings['self_radius'])
        if self.points is None:
            return
        self.scan_stamp = stamp_seconds(msg.header.stamp)
        self.scan_received = time.monotonic()

    def clearance(self,vx,vy):
        """Distancia ao obstaculo no corredor da direcao comandada.

        Minimo em 360 graus responde 'o que esta mais perto', que nao e a
        pergunta da frenagem: freia o que esta no caminho. Medido, o modelo
        antigo proibia a travessia da janela em qualquer velocidade, inclusive
        parado — a borda do painel fica a 0.13 m do drone e ele exigia 0.33 m.
        Tambem vetava passar ao lado de uma parede a 0.30 m voando paralelo,
        que nao e risco nenhum. Ver ADR 0014.

        A conta mora em `safety/corridor.py` porque o `bar_cross` faz a mesma
        pergunta para decidir se ja subiu o bastante, e duas contas diferentes
        para a mesma pergunta dariam um comportamento propondo avanco contra
        um veto, sem que nenhum dos dois dissesse por que.
        """
        return corridor_clearance(self.points,vx,vy,self.settings['radius'])

    def on_odom(self,msg):
        if finite_odom(msg,1.0):
            v = msg.twist.twist.linear
            self.speed = math.sqrt(v.x*v.x+v.y*v.y+v.z*v.z)
            self.altitude = msg.pose.pose.position.z
            self.odom_received = time.monotonic()

    def on_range(self,msg):
        """Altura ate o que estiver embaixo. Leitura fora de faixa e desconhecido."""
        if math.isfinite(msg.range) and msg.min_range <= msg.range <= msg.max_range:
            self.height = msg.range
            self.height_received = time.monotonic()

    def vertical_allowed(self,vz,stop):
        """Se a componente vertical cabe no que ha embaixo e acima.

        O eixo horizontal sempre teve LiDAR, frenagem e veto; o vertical nao
        tinha nada, e por isso o envelope simplesmente recusava qualquer vz.
        Liberar sem medir seria proteger um eixo e ignorar outro.

        Descida: o rangefinder mede direto a distancia ao que esta embaixo, e
        vale a mesma frenagem do horizontal. Subida: o teto vem do perfil,
        ancorado no topo dos postes da arena, contra a altitude da odometria.
        Sem leitura recente nao ha subida nem descida — condicao desconhecida
        e insegura (invariante 3).
        """
        if vz == 0.0:
            return True
        if abs(vz) > self.settings['max_climb_rate']:
            return False
        now = time.monotonic()
        if vz < 0:
            if self.height is None or now-self.height_received >= self.settings['timeout']:
                return False
            return self.height > stop+self.settings['radius']
        if self.altitude is None or now-self.odom_received >= self.settings['timeout']:
            return False
        return self.settings['max_altitude']-self.altitude > stop

    def update(self):
        if self.dormant(self.command_received):
            return
        out = self.envelope()
        t = self.settings['timeout']
        p = self.proposal(self.command,self.command_received,t)
        now = time.monotonic()
        scan_age = self.now()-self.scan_stamp
        reason, stop = 'ok', None
        if not p:
            reason = 'sem_proposta'
        elif not self.healthy():
            reason = 'saude'
        elif now-self.scan_received >= t:
            reason = 'scan_ausente'
        elif now-self.odom_received >= t:
            reason = 'odom_ausente'
        # 50 ms de tolerancia ao carimbo a frente do relogio, como nos demais
        # topicos carimbados: com tempo de simulacao a varredura chega antes
        # do /clock do mesmo instante (mediana -2 ms medida).
        elif not -0.05 <= scan_age < t:
            reason = 'scan_velho'
        else:
            vx,vy,vz,yaw = p['velocity']
            speed = max(self.speed,math.hypot(vx,vy))
            stop = stopping_distance(speed,self.settings['latency'],self.settings['deceleration'],self.settings['margin'])
            # O filtro guarda o minimo recente, entao ele segue conservador
            # mesmo quando o rumo muda: um eco proximo visto ha pouco continua
            # vetando ate expirar.
            self.distance = self.filter.update(self.clearance(vx,vy),now)
            vertical_stop = stopping_distance(abs(vz),self.settings['latency'],
                                              self.settings['deceleration'],self.settings['margin'])
            if not self.distance > stop+self.settings['radius']:
                reason = 'corredor'
            elif math.hypot(vx,vy) > self.settings['max_speed']:
                reason = 'velocidade'
            elif not self.vertical_allowed(vz,vertical_stop):
                reason = 'vertical'
            elif abs(yaw) > self.settings['max_yaw_rate']:
                reason = 'guinada'
            else:
                out = p
        self.pub.publish(String(data=json.dumps(out)))
        self.diag.publish(String(data=json.dumps({
            'reason': reason, 'stamp': self.now(),
            'distance_m': None if not math.isfinite(self.distance) else self.distance,
            'stop_m': stop, 'scan_age_s': None if not math.isfinite(scan_age) else scan_age,
            'speed_mps': None if not math.isfinite(self.speed) else self.speed})))


class VehicleCommandBridge(Base):
    def __init__(self):
        super().__init__('vehicle_command_bridge',['timeout','max_speed','max_yaw_rate',
                                                   'max_climb_rate'])
        self.declare_parameter('invert_body_y', rclpy.Parameter.Type.BOOL)
        self.invert_body_y = self.get_parameter('invert_body_y').value
        self.command = None
        self.received = -math.inf
        self.pub = self.create_publisher(TwistStamped,'/ap/cmd_vel',qos_profile_sensor_data)
        self.create_subscription(String,'/autonomy/cmd_safe',self.receive,10)
        self.tick(self.update)

    def receive(self,msg):
        self.command,self.received = msg,time.monotonic()

    def update(self):
        if self.dormant(self.received):
            return
        out = self.zero()
        p = self.proposal(self.command,self.received,self.settings['timeout'])
        if p and self.healthy() and self.count_publishers('/ap/cmd_vel') == 1:
            vx,vy,vz,yaw = p['velocity']
            # Ultima barreira: so o teto de velocidade. Quem decide se cabe o
            # que ha embaixo e acima e o shield, que tem rangefinder e
            # odometria; repetir o julgamento aqui com menos informacao daria
            # duas respostas para a mesma pergunta.
            if (math.hypot(vx,vy) <= self.settings['max_speed']
                    and abs(vz) <= self.settings['max_climb_rate']
                    and abs(yaw) <= self.settings['max_yaw_rate']):
                # ROS clock and the monotonic reception bound both enforce the original TTL.
                out.twist.linear.x,out.twist.linear.y,out.twist.linear.z,out.twist.angular.z = vx,vy,vz,yaw
                # Pinned AP_DDS version feeds Y directly into FRD body_to_earth.
                # Compensate only at the wire boundary; proposals remain ROS FLU.
                if self.invert_body_y:
                    out.twist.linear.y = -vy
        self.pub.publish(out)


#: Topicos produzidos pela propria cadeia de comando. Enquanto nenhum
#: comportamento pediu nada eles nao existem de proposito.
DORMANT_UNTIL_SEEN = ('/autonomy/cmd_selected', '/autonomy/cmd_safe', '/ap/cmd_vel')


class HealthSupervisor(Base):
    def __init__(self):
        super().__init__('health_supervisor',['timeout','degraded_covariance','max_covariance'])
        self.declare_parameter('localization_provider', rclpy.Parameter.Type.STRING)
        self.gps_reference = self.get_parameter('localization_provider').value == 'sitl_gps'
        if self.gps_reference and not self.get_parameter('use_sim_time').value:
            raise ValueError('GPS reference is simulation-only')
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
        if self.gps_reference:
            topics.pop('/ap/tf')
            topics.pop('/localization/external_nav_status')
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
            elif topic in HEALTH_IMAGE_TOPICS:
                # So o carimbo interessa aqui. Desserializar 640x480 bgr8 a
                # ~75 Hz custava 56% de CPU (14/set/2026); ler o CDR cru baixou,
                # mas RECEBER as tres imagens (~80 MB/s copiados para o Python)
                # ainda custava 71% (20/set/2026, ADR 0028). O camera_info sai
                # do mesmo driver, no mesmo ciclo e com o mesmo carimbo da
                # imagem, e tem poucas centenas de bytes: a prova de vida da
                # camera e a mesma. Fica registrada sob o nome do topico da
                # imagem, que e o que os perfis e o relatorio de saude conhecem.
                self.create_subscription(
                    CameraInfo, topic.rsplit('/', 1)[0]+'/camera_info',
                    lambda msg,t=topic: self.observe_camera_info(t,msg),
                    qos_profile_sensor_data,
                    callback_group=self.sensor_callbacks)
            else:
                qos = (HEALTH_RELIABLE_QOS if topic in HEALTH_RELIABLE_TOPICS
                       else qos_profile_sensor_data)
                callback_group = (
                    self.sensor_callbacks
                    if topic in HEALTH_SENSOR_CALLBACK_TOPICS
                    else self.critical_callbacks)
                # `/scan` carrega arrays dinamicos e ja derrubou este no duas
                # vezes em voo, junto com o escudo. Mesma rede do /ap/status.
                subscribe = (guarded_subscription
                             if topic == '/scan' else
                             lambda n,k,tp,cb,q,**e: n.create_subscription(k,tp,cb,q,**e))
                subscribe(self, typ, topic,
                          lambda msg,t=topic:self.observe(t,msg),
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

    def observe_stamp(self, topic, stamp):
        """Verificacao de frescor compartilhada por mensagem cheia e header cru.

        Devolve True se a amostra deve seguir sendo processada (mais nova
        que a ultima vista e dentro da janela de frescor); False se deve
        ser descartada em silencio.
        """
        if stamp <= self.last_stamps.get(topic,-math.inf):
            return False  # Repetition does not refresh freshness, nor erase a still-valid sample.
        if not -0.05 <= self.now()-stamp < self.settings['timeout']:
            return False
        self.last_stamps[topic] = stamp
        return True

    def observe_camera_info(self, topic, msg):
        if self.observe_stamp(topic, stamp_seconds(msg.header.stamp)):
            self.seen[topic] = time.monotonic()

    def observe_image_raw(self, topic, raw):
        stamp = header_stamp_from_raw(raw)
        if stamp is None or not self.observe_stamp(topic, stamp):
            return
        self.seen[topic] = time.monotonic()

    def observe(self,topic,msg):
        if topic == '/clock':
            stamp = stamp_seconds(msg.clock)
            if self.last_clock is not None and stamp <= self.last_clock:
                return
            self.last_clock = stamp
        elif hasattr(msg,'header'):
            if not self.observe_stamp(topic, stamp_seconds(msg.header.stamp)):
                return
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
        if topic == '/scan' and not scan_readable(msg):
            return
        if topic == '/range/down' and not (math.isfinite(msg.range) and msg.min_range <= msg.range <= msg.max_range):
            self.seen.pop(topic,None)
            return
        self.seen[topic] = time.monotonic()

    def update(self):
        # Um topico da cadeia so vira obrigatorio depois de ter aparecido uma
        # vez. Antes disso a cadeia esta dormente e nao quebrada (ADR 0011);
        # exigi-lo desde o inicio travava tudo — supervisor em HOLD, logo o
        # comportamento nao propunha, logo a cadeia nunca acordava. Depois de
        # visto, sumir continua sendo falha, que e o caso que importa.
        missing = [t for t in self.required
                   if (t not in DORMANT_UNTIL_SEEN or t in self.seen)
                   and time.monotonic()-self.seen.get(t,-math.inf) > self.settings['timeout']]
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



def release_after_failed_take(node):
    """Desfaz o que um `take_message` que levanta deixa para tras no rclpy Humble.

    Em `executors.py` o handler chama `beginning_execution(entity)` ANTES do
    take (linha 469) e so limpa `_executor_event` e chama `ending_execution`
    depois dele (481, 490). Se o take levanta — 'Unable to convert call
    argument to Python object', visto em tres nos ao mesmo tempo no run
    20260913T064735 — o grupo mutuamente exclusivo fica com a entidade como
    ativa para sempre e a entidade nunca volta ao wait set: tudo o que esta no
    grupo para de rodar, em silencio. O supervisor passou 2 min vendo todos os
    sensores ausentes e a pilha inteira em HOLD. Aqui o grupo e liberado e as
    entidades voltam ao wait set; a mensagem ruim ja foi consumida pelo rmw.
    """
    # `node.subscriptions` e afins sao geradores no Humble: materializados,
    # porque sao percorridos duas vezes.
    entity_lists = [list(node.subscriptions), list(node.timers), list(node.services),
                    list(node.clients), list(node.guards), list(node.waitables)]
    # O rclpy Humble nao expoe `node.callback_groups`: o grupo de cada entidade
    # esta nela mesma. Run 20260914T021720: o AttributeError daqui derrubou o
    # escudo, o supervisor e o bar_under no instante do failsafe — exatamente
    # quando a recuperacao existia para segurar a pilha.
    groups = [g for g in [getattr(node, 'default_callback_group', None)] if g is not None]
    groups += list(getattr(node, 'callback_groups', []))
    for entities in entity_lists:
        for entity in entities:
            group = getattr(entity, 'callback_group', None)
            if group is not None and not any(group is g for g in groups):
                groups.append(group)
    for group in groups:
        lock = getattr(group, '_lock', None)
        if hasattr(group, '_active_entity'):
            if lock is not None:
                with lock:
                    group._active_entity = None
            else:
                group._active_entity = None
    for entities in entity_lists:
        for entity in entities:
            if getattr(entity, '_executor_event', False):
                entity._executor_event = False

def run(cls,args=None,executor_threads=1):
    rclpy.init(args=args)
    node = cls()
    executor = (MultiThreadedExecutor(num_threads=executor_threads)
                if executor_threads > 1 else None)
    try:
        spinner = executor if executor is not None else rclpy.get_global_executor()
        spinner.add_node(node)
        while rclpy.ok():
            try:
                spinner.spin_once(timeout_sec=0.1)
            except RuntimeError as error:
                # Um `take` que falha na desserializacao ('Unable to convert
                # call argument', visto no health_supervisor no run
                # 20260913T060824) derrubava o no e, pela politica de processos
                # criticos, a pilha inteira em voo. Com o contexto vivo o erro
                # e de uma mensagem, nao do no: registra e segue.
                if not rclpy.ok():
                    break
                release_after_failed_take(node)
                node.get_logger().warning(f'take descartado e grupo liberado: {error}')
    except KeyboardInterrupt:
        pass
    except ExternalShutdownException:
        pass
    finally:
        if isinstance(node, VehicleCommandBridge) and rclpy.ok():
            node.pub.publish(node.zero())
        if executor is not None:
            executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
