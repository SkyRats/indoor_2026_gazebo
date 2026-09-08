"""
Detecta o vão AZUL da arena e publica a pose 3D dele — sem coordenada
hardcodada.

Por que a cor: o rulebook pinta as molduras de azul (abertura 600x500 mm) e
vermelho (400x400 mm) de propósito, para serem identificáveis. Ou seja, a
moldura colorida É o marcador semântico da prova. Como o tamanho físico é
conhecido, um solvePnP sobre os 4 cantos devolve a pose 6-DOF completa do vão
— posição E normal — igual a um ArUco, só que usando a moldura.

CORTE POR PROFUNDIDADE: segmentar azul sozinho nao basta. O painel da turbina
tambem e azul e fica visivel ATRAVES da abertura (o raio que passa pelo vao vai
cair nele 10 m adiante), entao a mascara funde moldura + turbina num blob so:
o blob sai maior que a moldura, a distancia e subestimada e o centroide e
puxado. Proporcao nao separa (1.23 contra 1.25) e o tom de azul tambem nao
(0.06/0.12/0.85 contra 0.11/0.11/0.78). O que separa e a distancia: a moldura
esta a ~2.5 m e a turbina a ~12 m. Por isso o no consome o par estereo e
descarta pixel azul alem de `max_depth`.

Publica:
  /gate/blue/pose   geometry_msgs/PoseStamped   pose do vão no frame da câmera
  /gate/blue/debug  sensor_msgs/Image           imagem com a detecção desenhada

O frame da pose é o da câmera (`frame_id` do camera_info): z para frente,
x para a direita, y para baixo. Quem consome converte para o frame que quiser
via TF.

Uso:
  ros2 run indoor_mission blue_gate_detector --ros-args -p use_sim_time:=true
"""
import cv2
import message_filters
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image

# o AP_DDS publica em best effort; com QoS reliable nao chega nada
AP_DDS_QOS = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)


def ordena_cantos(box):
    """Ordena 4 cantos como [sup-esq, sup-dir, inf-dir, inf-esq].

    Ordenar por ângulo em torno do centro parece natural mas deixa o sentido
    ambíguo, e aí o solvePnP planar devolve a solução espelhada (normal
    apontando para trás). Somar/subtrair coordenadas fixa o sentido.
    """
    s = box.sum(axis=1)
    d = np.diff(box, axis=1).ravel()
    return np.array([
        box[np.argmin(s)],   # sup-esq: menor x+y
        box[np.argmin(d)],   # sup-dir: menor y-x
        box[np.argmax(s)],   # inf-dir: maior x+y
        box[np.argmax(d)],   # inf-esq: maior y-x
    ], dtype=np.float32)


class BlueGateDetector(Node):
    def __init__(self):
        super().__init__('blue_gate_detector')

        self.declare_parameter('image_topic', '/zed_mini/left/image_raw')
        self.declare_parameter('right_topic', '/zed_mini/right/image_raw')
        self.declare_parameter('info_topic', '/zed_mini/left/camera_info')
        self.declare_parameter('right_info_topic', '/zed_mini/right/camera_info')
        # tudo azul alem disso e fundo (a turbina fica a ~12 m); a moldura do
        # vao so interessa de perto mesmo
        self.declare_parameter('max_depth', 6.0)
        # borda EXTERNA da moldura azul: abertura 0.60x0.50 + as barras de 3 cm
        self.declare_parameter('frame_width', 0.63)
        self.declare_parameter('frame_height', 0.53)
        self.declare_parameter('min_area_px', 400.0)
        self.declare_parameter('hsv_low', [100, 120, 40])
        self.declare_parameter('hsv_high', [135, 255, 255])
        self.declare_parameter('publish_debug', True)
        # so detecta depois de atingir a altura de decolagem: no chao a camera
        # ve a cena de esguelha e trava em azul que nao e o vao da vez
        self.declare_parameter('alt_minima', 0.80)
        self.declare_parameter('pose_topic', '/ap/pose/filtered')
        # coerencia tamanho-vs-profundidade: uma moldura real de frame_width a
        # d metros ocupa frame_width*fx/d pixels. Se o solvePnP (que mede pelo
        # TAMANHO aparente) discordar do estereo (que mede por DISPARIDADE),
        # nao e moldura — e fragmento, reflexo ou blob fundido.
        self.declare_parameter('tol_coerencia', 0.35)

        self.w = float(self.get_parameter('frame_width').value)
        self.h = float(self.get_parameter('frame_height').value)
        self.min_area = float(self.get_parameter('min_area_px').value)
        self.lo = np.array(self.get_parameter('hsv_low').value, np.uint8)
        self.hi = np.array(self.get_parameter('hsv_high').value, np.uint8)
        self.debug = bool(self.get_parameter('publish_debug').value)
        self.alt_min = float(self.get_parameter('alt_minima').value)
        self.tol_coer = float(self.get_parameter('tol_coerencia').value)
        self.alt = None
        self.no_ar = False
        self.max_depth = float(self.get_parameter('max_depth').value)

        self.K = None
        self.D = None
        self.baseline = None
        self.frame_id = 'camera'
        self.bridge = CvBridge()
        # numDisparities pequeno de proposito: 32/20.16 => enxerga de 0.63 m
        # ate o infinito, e e o suficiente pra separar 2.5 m de 12 m barato
        self.sgbm = cv2.StereoSGBM_create(
            minDisparity=0, numDisparities=32, blockSize=7,
            P1=8 * 7 * 7, P2=32 * 7 * 7,
            uniquenessRatio=10, speckleWindowSize=100, speckleRange=2)

        self.pose_pub = self.create_publisher(PoseStamped, '/gate/blue/pose', 10)
        self.dbg_pub = self.create_publisher(Image, '/gate/blue/debug', 1)
        self.create_subscription(
            PoseStamped, self.get_parameter('pose_topic').value, self.on_pose, AP_DDS_QOS)
        self.create_subscription(
            CameraInfo, self.get_parameter('info_topic').value, self.on_info, 10)
        self.create_subscription(
            CameraInfo, self.get_parameter('right_info_topic').value,
            self.on_right_info, 10)
        # sincronismo EXATO: o Gazebo publica os dois lados com o mesmo stamp
        # (medido: 0 ns de diferenca), entao nao precisa de aproximado
        sub_l = message_filters.Subscriber(
            self, Image, self.get_parameter('image_topic').value)
        sub_r = message_filters.Subscriber(
            self, Image, self.get_parameter('right_topic').value)
        self.sync = message_filters.TimeSynchronizer([sub_l, sub_r], 10)
        self.sync.registerCallback(self.on_stereo)

        self.n_det = 0
        self.get_logger().info(
            f'blue_gate_detector ativo: moldura {self.w:.2f}x{self.h:.2f} m -> /gate/blue/pose')

    def on_info(self, msg: CameraInfo):
        if self.K is None:
            self.K = np.array(msg.k, np.float64).reshape(3, 3)
            self.D = np.array(msg.d, np.float64) if len(msg.d) else np.zeros(5)
            self.frame_id = msg.header.frame_id or 'camera'
            self.get_logger().info(f'intrínsecos recebidos (fx={self.K[0,0]:.1f})')

    def on_pose(self, msg: PoseStamped):
        self.alt = msg.pose.position.z
        no_ar = self.alt >= self.alt_min
        if no_ar != self.no_ar:
            self.no_ar = no_ar
            self.get_logger().info(
                f'detecção {"LIGADA" if no_ar else "suspensa"} '
                f'(altitude {self.alt:.2f} m, mínima {self.alt_min:.2f} m)')

    def on_right_info(self, msg: CameraInfo):
        # P[3] = -fx * baseline: e daqui que sai a distancia entre as lentes
        if self.baseline is None and msg.p[0] != 0.0:
            self.baseline = abs(msg.p[3] / msg.p[0])
            self.get_logger().info(f'baseline do par: {self.baseline*1000:.1f} mm')

    def on_stereo(self, msg: Image, msg_r: Image):
        if self.K is None or self.baseline is None:
            return
        if not self.no_ar:
            # ainda no chao: publica so o debug, para dar para ver o que ele
            # veria, mas nao publica pose — assim ninguem trava alvo errado
            if self.debug:
                img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
                cv2.putText(img, f'no chao ({self.alt if self.alt is not None else 0:.2f} m)',
                            (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 165, 255), 2)
                self.dbg_pub.publish(self.bridge.cv2_to_imgmsg(img, 'bgr8'))
            return
        img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        img_r = self.bridge.imgmsg_to_cv2(msg_r, desired_encoding='bgr8')
        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, self.lo, self.hi)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))

        # Profundidade classifica o BLOB INTEIRO, nao pixel a pixel. Mascarar
        # por pixel parece obvio e esta errado: a disparidade falha nas barras
        # finas da moldura, aqueles pixels somem e o centroide desloca (medido:
        # +0.17 m de vies em x, comendo metade da margem da abertura).
        # Usar o percentil 10 da profundidade dentro do blob resolve os dois
        # casos: no blob fundido (moldura perto + turbina vista pelo vao) o
        # p10 vem da moldura, ~2.4 m; num blob que seja so turbina, ~12 m.
        gl = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        gr = cv2.cvtColor(img_r, cv2.COLOR_BGR2GRAY)
        disp = self.sgbm.compute(gl, gr).astype(np.float32) / 16.0
        with np.errstate(divide='ignore', invalid='ignore'):
            depth = np.where(disp > 0.5, self.K[0, 0] * self.baseline / disp, np.nan)

        cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        melhor = None
        for c in cnts:
            if cv2.contourArea(c) < self.min_area:
                continue
            rect = cv2.minAreaRect(c)
            (_, _), (rw, rh), _ = rect
            if rw < 5 or rh < 5:
                continue
            # a moldura é mais larga que alta (0.63 x 0.53); rejeita blobs com
            # proporção muito fora disso, que costumam ser reflexo ou recorte
            prop = max(rw, rh) / min(rw, rh)
            if prop > 2.2:
                continue
            sel = np.zeros(mask.shape, np.uint8)
            cv2.drawContours(sel, [c], -1, 255, -1)
            prof = depth[(sel > 0) & np.isfinite(depth)]
            if prof.size < 20:
                continue
            p10 = float(np.percentile(prof, 10))
            if p10 > self.max_depth:
                continue          # turbina ou vao de tras, nao a moldura daqui
            # Escolhe o MAIS PROXIMO, nao o de maior area. A arena tem dois vaos
            # azuis (janela da M1 em x=2.48 e entrada da sala escura em x=9.97)
            # mais o painel da turbina; visto de angulo, um vao distante pode
            # render blob maior que o proximo. O proximo e sempre o que interessa
            # — a missao atravessa um de cada vez.
            # distancia implicita no TAMANHO do blob, para comparar com o estereo
            (_, _), (rw2, rh2), _ = rect
            largura_px = max(rw2, rh2)
            z_tam = self.K[0, 0] * self.w / largura_px if largura_px > 1 else 1e9
            erro_rel = abs(z_tam - p10) / max(p10, 1e-3)
            if erro_rel > self.tol_coer:
                continue      # tamanho nao bate com a profundidade: nao e moldura
            if melhor is None or p10 < melhor[0]:
                melhor = (p10, rect)

        if melhor is None:
            if self.debug:
                self.dbg_pub.publish(self.bridge.cv2_to_imgmsg(img, 'bgr8'))
            return

        _, rect = melhor
        box = ordena_cantos(cv2.boxPoints(rect))
        obj = np.array([
            [-self.w / 2, -self.h / 2, 0.0],
            [self.w / 2, -self.h / 2, 0.0],
            [self.w / 2, self.h / 2, 0.0],
            [-self.w / 2, self.h / 2, 0.0],
        ], np.float32)

        ok, rvec, tvec = cv2.solvePnP(obj, box, self.K, self.D,
                                      flags=cv2.SOLVEPNP_IPPE)
        if not ok:
            return

        R, _ = cv2.Rodrigues(rvec)
        # quaternion a partir da matriz de rotação
        tr = R.trace()
        if tr > 0:
            s = 0.5 / np.sqrt(tr + 1.0)
            qw, qx, qy, qz = 0.25 / s, (R[2, 1] - R[1, 2]) * s, \
                (R[0, 2] - R[2, 0]) * s, (R[1, 0] - R[0, 1]) * s
        else:
            i = int(np.argmax([R[0, 0], R[1, 1], R[2, 2]]))
            if i == 0:
                s = 2.0 * np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
                qw, qx, qy, qz = (R[2, 1] - R[1, 2]) / s, 0.25 * s, \
                    (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s
            elif i == 1:
                s = 2.0 * np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
                qw, qx, qy, qz = (R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, \
                    0.25 * s, (R[1, 2] + R[2, 1]) / s
            else:
                s = 2.0 * np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
                qw, qx, qy, qz = (R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, \
                    (R[1, 2] + R[2, 1]) / s, 0.25 * s

        p = PoseStamped()
        p.header.stamp = msg.header.stamp     # stamp da imagem, não "agora"
        p.header.frame_id = self.frame_id
        p.pose.position.x = float(tvec[0])
        p.pose.position.y = float(tvec[1])
        p.pose.position.z = float(tvec[2])
        p.pose.orientation.w = float(qw)
        p.pose.orientation.x = float(qx)
        p.pose.orientation.y = float(qy)
        p.pose.orientation.z = float(qz)
        self.pose_pub.publish(p)

        self.n_det += 1
        if self.n_det == 1:
            self.get_logger().info(
                f'primeiro vão azul detectado a {np.linalg.norm(tvec):.2f} m')

        if self.debug:
            cv2.drawContours(img, [box.astype(int)], 0, (0, 255, 0), 2)
            for k, (px, py) in enumerate(box.astype(int)):
                cv2.circle(img, (px, py), 4, (0, 0, 255), -1)
                cv2.putText(img, str(k), (px + 5, py), cv2.FONT_HERSHEY_SIMPLEX,
                            0.4, (0, 255, 255), 1)
            cv2.putText(img, f'{np.linalg.norm(tvec):.2f} m',
                        (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
            self.dbg_pub.publish(self.bridge.cv2_to_imgmsg(img, 'bgr8'))


def main(args=None):
    rclpy.init(args=args)
    node = BlueGateDetector()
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
