"""Relevo de la posicion real de la esfera a /ball_position (Etapa 7).

Herramienta de PRUEBA, no parte del sistema final: copia la posicion real que
publica Gazebo (/ball/ground_truth, PoseStamped) en /ball_position
(PointStamped, marco "tablero"), el mismo topico que publica la percepcion.

Sirve para probar la fisica y el control de un laberinto nuevo sin depender
todavia de la camara: si el lazo funciona con la posicion perfecta, cualquier
fallo posterior con la camara es de la percepcion. Se usa con
sistema_grande.launch.py fuente:=gt.

Como el tablero gira alrededor de su centro y se inclina pocos grados, la
posicion en el mundo coincide con la del tablero con un error menor de 1 mm.
"""

import rclpy
from geometry_msgs.msg import PointStamped, PoseStamped
from rclpy.node import Node


class GtRelayNode(Node):
    def __init__(self):
        super().__init__("gt_relay_node")
        self.declare_parameter("frame_id", "tablero")
        self.frame_id = self.get_parameter("frame_id").value
        self.pub = self.create_publisher(PointStamped, "/ball_position", 10)
        self.sub = self.create_subscription(
            PoseStamped, "/ball/ground_truth", self.cb, 10)
        self.get_logger().warn(
            "gt_relay_node: /ball_position viene de la posicion REAL de Gazebo "
            "(modo de prueba, sin camara)")

    def cb(self, msg: PoseStamped):
        p = PointStamped()
        p.header = msg.header
        p.header.frame_id = self.frame_id
        p.point.x = msg.pose.position.x
        p.point.y = msg.pose.position.y
        p.point.z = 0.0
        self.pub.publish(p)


def main(args=None):
    rclpy.init(args=args)
    nodo = GtRelayNode()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
