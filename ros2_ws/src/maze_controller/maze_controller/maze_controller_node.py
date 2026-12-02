"""Nodo del controlador (Etapa 4).

Convierte la posicion de la esfera y la ruta planificada en inclinaciones de
la plataforma, con un PD por eje y punto de anticipacion (controller_core).

Topicos:
    sub  /ball_position     geometry_msgs/PointStamped  posicion de la esfera
    sub  /maze/path         nav_msgs/Path               ruta a seguir
    pub  /maze/tilt_command geometry_msgs/Vector3       inclinaciones (rad): x, y
    pub  /cmd_joint_x       std_msgs/Float64            (opcional) comando joint X
    pub  /cmd_joint_y       std_msgs/Float64            (opcional) comando joint Y

La salida principal es /maze/tilt_command. Si el parametro publicar_joints es
true, el nodo tambien publica directamente los comandos de las articulaciones
de Gazebo, para poder cerrar el lazo sin un nodo actuador aparte (util para la
evidencia; en la Etapa 5 esta conversion la hara el actuador).

La velocidad de la esfera no la mide la percepcion, asi que el nodo la estima
derivando la posicion entre mensajes y la pasa por el filtro del controlador.
"""

import math

import rclpy
from geometry_msgs.msg import PointStamped, Vector3
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from std_msgs.msg import Float64

from maze_controller import controller_core as cc


def _qos_latched() -> QoSProfile:
    return QoSProfile(
        depth=1,
        reliability=QoSReliabilityPolicy.RELIABLE,
        durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
    )


class MazeControllerNode(Node):
    def __init__(self):
        super().__init__("maze_controller_node")

        self.declare_parameter("omega_n", 4.0)
        self.declare_parameter("zeta", 0.7)
        self.declare_parameter("tau_v", 0.01)
        self.declare_parameter("tol_waypoint", 0.010)
        self.declare_parameter("publicar_joints", True)

        self.params = cc.ParametrosControl(
            omega_n=self.get_parameter("omega_n").value,
            zeta=self.get_parameter("zeta").value,
            tau_v=self.get_parameter("tau_v").value,
            tol_waypoint=self.get_parameter("tol_waypoint").value,
        )
        self.publicar_joints = self.get_parameter("publicar_joints").value

        self.estado = cc.EstadoControlador()
        self.ruta = []
        self.pos = None
        self.pos_prev = None
        self.t_prev = None
        self.vel = (0.0, 0.0)

        self.sub_pos = self.create_subscription(
            PointStamped, "/ball_position", self.cb_pos, 10)
        self.sub_path = self.create_subscription(
            Path, "/maze/path", self.cb_path, _qos_latched())

        self.pub_tilt = self.create_publisher(Vector3, "/maze/tilt_command", 10)
        if self.publicar_joints:
            self.pub_jx = self.create_publisher(Float64, "/cmd_joint_x", 10)
            self.pub_jy = self.create_publisher(Float64, "/cmd_joint_y", 10)

        # Lazo de control a 50 Hz.
        self.dt = 0.02
        self.timer = self.create_timer(self.dt, self.cb_control)
        self.get_logger().info("maze_controller_node listo")

    def cb_path(self, msg: Path):
        self.ruta = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        self.estado = cc.EstadoControlador()
        self.get_logger().info(f"Ruta recibida: {len(self.ruta)} puntos")

    def cb_pos(self, msg: PointStamped):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        p = (msg.point.x, msg.point.y)
        # Estima la velocidad derivando la posicion entre mensajes.
        if self.pos_prev is not None and self.t_prev is not None:
            dt = t - self.t_prev
            if dt > 1e-4:
                self.vel = ((p[0] - self.pos_prev[0]) / dt,
                            (p[1] - self.pos_prev[1]) / dt)
        self.pos = p
        self.pos_prev = p
        self.t_prev = t

    def cb_control(self):
        if not self.ruta or self.pos is None:
            return
        thx, thy = cc.calcular_inclinacion(
            self.ruta, self.pos, self.vel, self.estado, self.params, self.dt)

        tilt = Vector3()
        tilt.x = float(thx)
        tilt.y = float(thy)
        tilt.z = 0.0
        self.pub_tilt.publish(tilt)

        if self.publicar_joints:
            # Mapea la inclinacion deseada a la articulacion correspondiente.
            self.pub_jx.publish(Float64(data=float(thx)))
            self.pub_jy.publish(Float64(data=float(thy)))


def main(args=None):
    rclpy.init(args=args)
    nodo = MazeControllerNode()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
