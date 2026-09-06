"""
Atravessa o vão AZUL da arena, guiado pela visão — sem coordenada hardcodada.

Consome /gate/blue/pose (do blue_gate_detector) e comanda /ap/cmd_vel.

POR QUE ISTO NÃO É TRABALHO PARA O A* DO point_to_point_nav. Aquele planeja em
um OccupancyGrid 2D. O vão azul está a 1.60 m de ALTURA: no grid, o painel da
janela é só um obstáculo, e o A* contorna o painel inteiro em vez de passar
pelo buraco. Passar por uma abertura é um comportamento próprio, não um
problema de caminho livre.

CONVENÇÕES, que é onde se erra o sinal:
  /gate/blue/pose vem no frame ÓPTICO da câmera: x direita, y baixo, z frente.
  /ap/cmd_vel vai em ENU do MUNDO (frame_id 'map'), não no corpo — por isso o
  nó precisa do yaw do drone (/ap/pose/filtered) para girar o erro da câmera
  para o mundo.

MÁQUINA DE ESTADOS
  BUSCA    parado, esperando detecção estável
  ALINHA   zera o erro lateral e vertical mantendo distância de aproximação
  PASSA    avança com velocidade constante, ainda corrigindo lateral/vertical
  LIMPA    às cegas: perto do vão ele sai do campo de visão (a 0.6 m uma
           moldura de 0.63 m já não cabe num FOV de 90 graus), então o último
           trecho é por odometria
  FIM      segura posição

Uso:
  ros2 run indoor_mission blue_gate_traverse --ros-args -p use_sim_time:=true
"""
import math

import rclpy
from ardupilot_msgs.msg import Status
from geometry_msgs.msg import PoseStamped, TwistStamped
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

AP_DDS_QOS = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
ARDUCOPTER_MODE_GUIDED = 4


def yaw_de(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def limita(v, lim):
    return max(-lim, min(lim, v))


class BlueGateTraverse(Node):
    def __init__(self):
        super().__init__('blue_gate_traverse')

        self.declare_parameter('dist_aproximacao', 1.30)
        self.declare_parameter('tol_alinhamento', 0.06)
        self.declare_parameter('v_frente', 0.35)
        self.declare_parameter('v_lateral_max', 0.45)
        self.declare_parameter('kp_lateral', 1.1)
        self.declare_parameter('kp_frente', 0.6)
        self.declare_parameter('dist_cega', 0.85)
        self.declare_parameter('dist_limpar', 1.30)
        self.declare_parameter('timeout_deteccao', 1.0)
        # guardas: o no nao deve engatar com o drone no chao nem aceitar uma
        # distancia implausivel. Sem isto ele entrou em ALINHA com "vao a
        # 0.23 m" ainda pousado, tendo pego um azul qualquer da cena.
        self.declare_parameter('alt_minima', 0.80)
        self.declare_parameter('dist_min_valida', 0.50)
        self.declare_parameter('dist_max_valida', 8.00)
        # uma vez travado num vao, rejeita deteccao que salte para longe:
        # e outro vao azul da arena, nao o que estamos atravessando
        self.declare_parameter('salto_max', 1.00)

        g = lambda n: self.get_parameter(n).value
        self.d_aprox = float(g('dist_aproximacao'))
        self.tol = float(g('tol_alinhamento'))
        self.v_fwd = float(g('v_frente'))
        self.v_lat_max = float(g('v_lateral_max'))
        self.kp_lat = float(g('kp_lateral'))
        self.kp_fwd = float(g('kp_frente'))
        self.d_cega = float(g('dist_cega'))
        self.d_limpar = float(g('dist_limpar'))
        self.timeout = float(g('timeout_deteccao'))
        self.alt_min = float(g('alt_minima'))
        self.d_min_ok = float(g('dist_min_valida'))
        self.d_max_ok = float(g('dist_max_valida'))
        self.salto_max = float(g('salto_max'))

        self.estado = 'BUSCA'
        self.pose = None
        self.status = None
        self.vao = None            # (dx, dy, dz) do vão no mundo, a partir do drone
        self.t_vao = None
        self.p_inicio_limpa = None
        self.n_alinhado = 0

        self.create_subscription(PoseStamped, '/ap/pose/filtered', self.on_pose, AP_DDS_QOS)
        self.create_subscription(Status, '/ap/status', self.on_status, AP_DDS_QOS)
        self.create_subscription(PoseStamped, '/gate/blue/pose', self.on_gate, 10)
        self.cmd = self.create_publisher(TwistStamped, '/ap/cmd_vel', AP_DDS_QOS)
        self.create_timer(0.05, self.tick)

        self.get_logger().info(
            f'blue_gate_traverse ativo: aproxima a {self.d_aprox} m, '
            f'passa a {self.v_fwd} m/s')

    # ---------------- entradas ----------------
    def on_pose(self, msg):
        self.pose = msg

    def on_status(self, msg):
        self.status = msg

    def on_gate(self, msg):
        """Converte a pose do vão do frame óptico para deslocamento no mundo."""
        if self.pose is None:
            return
        # óptico -> corpo: x_corpo = z_cam (frente), y_corpo = -x_cam (esquerda),
        #                  z_corpo = -y_cam (cima)
        fx = msg.pose.position.z
        fy = -msg.pose.position.x
        fz = -msg.pose.position.y
        if not (self.d_min_ok <= fx <= self.d_max_ok):
            return          # blob azul a distancia implausivel: nao e o vao
        # Guarda no frame do CORPO (frente, esquerda, cima) e NAO no mundo.
        # Fixar "o eixo de aproximacao e o X do mundo" estava errado: o frame do
        # ArduPilot esta rodado +90 graus em relacao ao mundo do Gazebo (medido),
        # entao dx era o desvio lateral e dy a distancia — o no lia um pelo outro
        # e mandava o drone de lado. No frame do corpo nao ha eixo a supor.
        novo = (fx, fy, fz)
        # trava de alvo: depois de engatar, ignora deteccao que pule para longe
        if self.estado in ('ALINHA', 'PASSA') and self.vao is not None:
            salto = math.dist(novo, self.vao)
            if salto > self.salto_max:
                self.get_logger().warn(
                    f'deteccao saltou {salto:.2f} m — ignorando (outro vão azul?)')
                return
        self.vao = novo
        self.t_vao = self.get_clock().now()

    # ---------------- utilidades ----------------
    def pronto(self):
        if (self.status is None or not self.status.armed
                or self.status.mode != ARDUCOPTER_MODE_GUIDED
                or self.pose is None):
            return False
        # so engata em voo: no chao a camera ve a cena de esguelha e detecta
        # azul que nao e o vao
        return self.pose.pose.position.z >= self.alt_min

    def vao_fresco(self):
        if self.vao is None or self.t_vao is None:
            return False
        idade = (self.get_clock().now() - self.t_vao).nanoseconds / 1e9
        return idade < self.timeout

    def envia(self, vx_corpo, vy_corpo, vz):
        """Recebe velocidade no frame do CORPO e publica no frame do AP.

        O /ap/cmd_vel vai em frame_id 'map', que NAO e o mundo do Gazebo: esta
        rodado +90 graus. Rotacionar pelo yaw do proprio drone resolve sem
        precisar saber de quanto e a defasagem.
        """
        y = yaw_de(self.pose.pose.orientation) if self.pose else 0.0
        m = TwistStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'map'
        m.twist.linear.x = float(vx_corpo * math.cos(y) - vy_corpo * math.sin(y))
        m.twist.linear.y = float(vx_corpo * math.sin(y) + vy_corpo * math.cos(y))
        m.twist.linear.z = float(vz)
        self.cmd.publish(m)

    def muda(self, novo, motivo=''):
        if novo != self.estado:
            self.get_logger().info(f'{self.estado} -> {novo} {motivo}')
            self.estado = novo

    # ---------------- laço ----------------
    def tick(self):
        # NAO publicar quando nao esta no comando. Em GUIDED, mandar velocidade
        # zero NAO e "nao fazer nada": e um comando ativo que troca o sub-modo
        # de TakeOff para Velocity e CANCELA a decolagem. Publicando zeros a
        # 20 Hz este no impedia o proprio takeoff — o drone ficava no chao e
        # desarmava no timeout de 10 s, sem nenhuma mensagem de erro.
        if not self.pronto():
            self.estado = 'BUSCA'
            return

        if self.estado in ('BUSCA', 'ALINHA', 'PASSA') and not self.vao_fresco():
            if self.estado == 'PASSA':
                self.inicia_limpa('detecção perdida na aproximação')
            else:
                self.muda('BUSCA', '(sem detecção)')
            return          # idem: silencio, nao zero

        if self.estado == 'FIM':
            return          # missao acabou, devolve o controle

        if self.estado == 'LIMPA':
            self.roda_limpa()
            return

        # (frente, esquerda, cima) no frame do corpo
        dist, err_lat, err_ver = self.vao

        if self.estado == 'BUSCA':
            self.muda('ALINHA', f'(vão a {dist:.2f} m)')

        vy = limita(self.kp_lat * err_lat, self.v_lat_max)
        vz = limita(self.kp_lat * err_ver, self.v_lat_max)

        if self.estado == 'ALINHA':
            # mantém a distância de aproximação enquanto centraliza
            vx = limita(self.kp_fwd * (dist - self.d_aprox), self.v_fwd)
            if abs(err_lat) < self.tol and abs(err_ver) < self.tol:
                self.n_alinhado += 1
                if self.n_alinhado >= 10:      # ~0.5 s estável
                    self.muda('PASSA', f'(erro lat {err_lat*100:+.1f} cm, '
                                       f'ver {err_ver*100:+.1f} cm)')
            else:
                self.n_alinhado = 0
            self.envia(vx, vy, vz)
            return

        if self.estado == 'PASSA':
            if dist < self.d_cega:
                self.inicia_limpa(f'(vão a {dist:.2f} m, saindo do campo de visão)')
                return
            self.envia(self.v_fwd, vy, vz)

    def inicia_limpa(self, motivo):
        self.p_inicio_limpa = self.pose.pose.position
        self.muda('LIMPA', motivo)
        self.envia(self.v_fwd, 0.0, 0.0)

    def roda_limpa(self):
        p, p0 = self.pose.pose.position, self.p_inicio_limpa
        andou = math.dist((p.x, p.y, p.z), (p0.x, p0.y, p0.z))
        if andou >= self.d_limpar:
            self.muda('FIM', f'(atravessou, {andou:.2f} m às cegas)')
            self.envia(0.0, 0.0, 0.0)
        else:
            self.envia(self.v_fwd, 0.0, 0.0)


def main(args=None):
    rclpy.init(args=args)
    node = BlueGateTraverse()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
