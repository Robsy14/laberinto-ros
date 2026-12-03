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
        self.declare_parameter("limite_ang", cc.LIMITE_ANG)
        self.declare_parameter("celda", 0.040)
        self.declare_parameter("publicar_joints", True)

        self.params = cc.ParametrosControl(
            omega_n=self.get_parameter("omega_n").value,
            zeta=self.get_parameter("zeta").value,
            tau_v=self.get_parameter("tau_v").value,
            tol_waypoint=self.get_parameter("tol_waypoint").value,
            limite_ang=self.get_parameter("limite_ang").value,
            celda=self.get_parameter("celda").value,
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
        nueva = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        # El publicador del planner es 'latched' (TRANSIENT_LOCAL). La misma
        # ruta puede reentregarse (al (re)suscribirse o por QoS) a mitad del
        # recorrido. Reiniciar el indice de anticipacion en ese caso haria que
        # el control vuelva a apuntar al PRIMER waypoint (S) y la esfera se
        # devuelva. Solo reinicia el estado si la ruta CAMBIO de contenido.
        if nueva == self.ruta:
            return
        self.ruta = nueva
        self.estado = cc.EstadoControlador()
        self.get_logger().info(f"Ruta recibida: {len(self.ruta)} puntos")

    def cb_pos(self, msg: PointStamped):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        p = (msg.point.x, msg.point.y)
        # Estima la velocidad derivando la posicion entre mensajes.
        if self.pos_prev is not None and self.t_prev is not None:
            dt = t - self.t_prev
            # Si la percepcion dejo de publicar un rato (los marcadores ArUco
            # salieron de cuadro con el tablero inclinado), el salto de
            # posicion al reaparecer produce una velocidad enorme y falsa que
            # dispara el control y lanza la esfera contra una pared. En ese
            # caso NO estimamos velocidad con ese dt largo: la ponemos a 0 y
            # reanudamos la derivacion en el siguiente mensaje.
            if 1e-4 < dt < 0.15:
                self.vel = ((p[0] - self.pos_prev[0]) / dt,
                            (p[1] - self.pos_prev[1]) / dt)
            elif dt >= 0.15:
                self.vel = (0.0, 0.0)
        self.pos = p
        self.pos_prev = p
        self.t_prev = t

    def _jx_cmd(self, thx, thy):
        # Mapeo eje de control -> articulacion de Gazebo. RE-CARACTERIZADO de
        # forma determinista (tilt sostenido desde celdas abiertas, Etapa 6):
        #   +joint_x  ->  esfera se mueve en -y
        #   -joint_x  ->  esfera se mueve en +y
        #   +joint_y  ->  esfera se mueve en +x
        #   -joint_y  ->  esfera se mueve en -x
        # El controller_core produce thx = inclinacion para mover en +x y
        # thy = inclinacion para mover en +y. Por tanto, para las 4 direcciones:
        #   joint_x = -thy   (para +y -> joint_x negativo)
        #   joint_y = +thx   (para +x -> joint_y positivo)
        # Este mapeo ya era el correcto; el fallo direccional NO era de signo,
        # sino del lookahead tras teletransporte (ver controller_core) y de la
        # inclinacion maxima insuficiente para desatascar (ver controller.yaml).
        return -thy

    def _jy_cmd(self, thx, thy):
        return thx

    def cb_control(self):
        if not self.ruta or self.pos is None:
            # Aun sin ruta o sin posicion: mantener la plataforma NIVELADA.
            # El JointPositionController no sostiene el tablero por si solo
            # (sin comando, el tablero vuelca a su limite por gravedad y la
            # esfera rueda fuera de S antes de que el control actue). Publicar
            # 0 de forma continua desde el arranque la mantiene plana en S.
            if self.publicar_joints:
                self.pub_jx.publish(Float64(data=0.0))
                self.pub_jy.publish(Float64(data=0.0))
            return
        thx, thy = cc.calcular_inclinacion(
            self.ruta, self.pos, self.vel, self.estado, self.params, self.dt)

        tilt = Vector3()
        tilt.x = float(thx)
        tilt.y = float(thy)
        tilt.z = 0.0
        self.pub_tilt.publish(tilt)

        if self.publicar_joints:
            # Mapeo eje de control -> articulacion de Gazebo
            # (caracterizado de forma determinista; ver _jx_cmd/_jy_cmd).
            self.pub_jx.publish(Float64(data=float(self._jx_cmd(thx, thy))))
            self.pub_jy.publish(Float64(data=float(self._jy_cmd(thx, thy))))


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
