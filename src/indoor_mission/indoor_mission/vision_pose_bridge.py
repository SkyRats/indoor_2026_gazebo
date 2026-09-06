"""
Republica a odometria do RTAB-Map (/rtabmap/odom) como uma transformada
odom->base_link em /ap/tf, que o AP_DDS do ArduPilot consome nativamente
como fonte de VisualOdom (mesmo backend usado por VISO_TYPE=1/MAVLink, só
que via DDS -- ver AP_DDS_External_Odom::handle_external_odom no ArduPilot).

Os nomes de frame precisam ser exatamente "odom" e "base_link" (checados
por comparação de string no lado do ArduPilot).

SEM GPS, ESTE NÓ É A ÚNICA FONTE DE POSIÇÃO DO EKF3. Ele tem que estar de pé
antes do arme e continuar de pé o voo inteiro -- inclusive com o piloto no
manual, porque o EKF depende dele igual. Suba pela vision_bridge.launch.py,
que o levanta de novo se cair.

Duas coisas aqui existem por causa de falhas silenciosas reais:

  1. O stamp repassado é o da odometria de origem, NÃO o relógio de agora.
     Carimbar com now() manda tempo de parede (~1.79e9 s) junto de dados em
     tempo de simulação (~85 s); o ArduPilot descarta tudo por achar velho
     demais, sem dizer nada. Rode sempre com use_sim_time coerente.

  2. Um watchdog avisa quando a odometria seca. Se o RTAB-Map perde tracking,
     este nó simplesmente para de publicar -- que é o comportamento certo
     (melhor calar do que repetir pose velha e enganar o EKF), mas some da
     tela. O aviso torna visível que a fonte de posição caiu.
"""
import math

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage
from geometry_msgs.msg import TransformStamped


class VisionPoseBridge(Node):
    def __init__(self):
        super().__init__('vision_pose_bridge')

        self.declare_parameter('odom_topic', '/rtabmap/odom')
        self.declare_parameter('odom_timeout', 1.0)
        odom_topic = self.get_parameter('odom_topic').value
        self.timeout = float(self.get_parameter('odom_timeout').value)

        self.pub = self.create_publisher(TFMessage, '/ap/tf', 10)
        self.create_subscription(Odometry, odom_topic, self.on_odom, 10)

        self.n = 0
        self.ultimo = None
        self.avisado = False
        self.descartando = False
        if self.timeout > 0:
            self.create_timer(0.5, self.watchdog)

        sim = self.get_parameter('use_sim_time').value
        self.get_logger().info(
            f'vision_pose_bridge ativo (DDS): {odom_topic} -> /ap/tf '
            f'(odom->base_link), use_sim_time={sim}')
        if not sim:
            self.get_logger().warn(
                'use_sim_time=false: correto em hardware, ERRADO na simulação — '
                'na simulação o ArduPilot vai descartar todas as poses.')

    def on_odom(self, msg: Odometry):
        # O RTAB-Map sinaliza PERDA DE TRACKING publicando odometria nula:
        # pose zerada, quaternion [0,0,0,0] e covariancia 9999. Repassar isso
        # cru derruba o ArduPilot com erro interno —
        #   quaternion.cpp:673  INTERNAL_ERROR(flow_of_control)
        #   "The code goes here if the quaternion is [0,0,0,0]."
        # e o erro fica LATCHADO: recusa armar ate reiniciar o SITL.
        # Melhor calar do que entregar pose invalida.
        q = msg.pose.pose.orientation
        norma = math.sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z)
        if norma < 0.9 or not math.isfinite(norma):
            self._descarta('quaternion inválido (norma %.3f)' % norma)
            return
        if msg.pose.covariance[0] >= 9999.0:
            self._descarta('RTAB-Map marcou odometria como perdida (cov 9999)')
            return

        t = TransformStamped()
        # stamp da odometria de origem: a pose vale para o instante em que a
        # imagem foi tirada, não para agora
        t.header.stamp = msg.header.stamp
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'
        p = msg.pose.pose.position
        t.transform.translation.x = p.x
        t.transform.translation.y = p.y
        t.transform.translation.z = p.z
        t.transform.rotation = msg.pose.pose.orientation

        out = TFMessage()
        out.transforms = [t]
        self.pub.publish(out)

        self.ultimo = self.get_clock().now()
        self.n += 1
        if self.descartando:
            self.get_logger().info('odometria válida de novo')
            self.descartando = False
        if self.avisado:
            self.get_logger().info('odometria voltou — fonte de posição restabelecida')
            self.avisado = False
        if self.n == 1:
            self.get_logger().info('primeira pose repassada para /ap/tf')

    def _descarta(self, motivo):
        """Nao publica e avisa uma vez por episodio, sem inundar o log."""
        if not self.descartando:
            self.descartando = True
            self.get_logger().warn(f'odometria descartada: {motivo}')

    def watchdog(self):
        if self.ultimo is None or self.avisado:
            return
        idade = (self.get_clock().now() - self.ultimo).nanoseconds / 1e9
        # Idade absurda logo apos subir e salto do relogio, nao falha: com
        # use_sim_time o no comeca com o relogio em 0 e so pula para o tempo
        # da simulacao quando a primeira mensagem de /clock chega. Descartar
        # evita um ERROR alarmante e falso na partida.
        if idade > 30.0 and self.n < 50:
            self.ultimo = self.get_clock().now()
            return
        if idade > self.timeout:
            self.get_logger().error(
                f'sem odometria há {idade:.1f}s — o EKF está SEM fonte de posição. '
                'Confira se o RTAB-Map está publicando e se não perdeu tracking.')
            self.avisado = True


def main(args=None):
    rclpy.init(args=args)
    node = VisionPoseBridge()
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
