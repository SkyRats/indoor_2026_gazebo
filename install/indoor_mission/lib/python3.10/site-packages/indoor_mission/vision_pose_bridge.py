"""
Republica a odometria do RTAB-Map (/rtabmap/odom) como uma transformada
odom->base_link em /ap/tf, que o AP_DDS do ArduPilot consome nativamente
como fonte de VisualOdom (mesmo backend usado por VISO_TYPE=1/MAVLink, só
que via DDS -- ver AP_DDS_External_Odom::handle_external_odom no ArduPilot).

Os nomes de frame precisam ser exatamente "odom" e "base_link" (checados
por comparação de string no lado do ArduPilot).
"""
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage
from geometry_msgs.msg import TransformStamped


class VisionPoseBridge(Node):
    def __init__(self):
        super().__init__('vision_pose_bridge')
        self.pub = self.create_publisher(TFMessage, '/ap/tf', 10)
        self.create_subscription(Odometry, '/rtabmap/odom', self.on_odom, 10)
        self.get_logger().info('vision_pose_bridge ativo (DDS): /rtabmap/odom -> /ap/tf (odom->base_link)')

    def on_odom(self, msg: Odometry):
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        t.transform.translation.x = p.x
        t.transform.translation.y = p.y
        t.transform.translation.z = p.z
        t.transform.rotation = q

        out = TFMessage()
        out.transforms = [t]
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = VisionPoseBridge()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
