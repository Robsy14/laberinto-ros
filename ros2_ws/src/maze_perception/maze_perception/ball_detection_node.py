"""Nodo de deteccion de la esfera (Etapa 2).

Se suscribe a /camera/image_raw, procesa cada cuadro con perception_core
(ArUco -> homografia -> esfera por color) y publica la posicion estimada de
la esfera en el marco del tablero.

Topicos:
    sub  /camera/image_raw     sensor_msgs/Image
    pub  /ball_position        geometry_msgs/PointStamped   (x, y en metros)
    pub  /perception/debug_image  sensor_msgs/Image         (opcional)

Parametros (ros2 param): n, cell_size, usar_aruco, aruco_dict, y los umbrales
HSV. Al exponer n y cell_size como parametros, el mismo nodo sirve para un
laberinto 7x7 o 31x31 sin tocar el codigo.
"""

import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from sensor_msgs.msg import Image

from maze_perception import perception_core as pc


class BallDetectionNode(Node):
    def __init__(self):
        super().__init__("ball_detection_node")

        # Parametros escalables
        self.declare_parameter("n", 7)
        self.declare_parameter("cell_size", 0.040)
        self.declare_parameter("usar_aruco", True)
        self.declare_parameter("aruco_dict", "DICT_4X4_50")
        self.declare_parameter("frame_id", "tablero")
        self.declare_parameter("publicar_debug", True)
        # Distancia del centro de la plataforma al centro de cada ArUco (m).
        # 0.170 en el 7x7; el modelo grande la calcula al generarse.
        self.declare_parameter("aruco_off", 0.170)

        n = self.get_parameter("n").value
        cell = self.get_parameter("cell_size").value
        usar_aruco = self.get_parameter("usar_aruco").value
        aruco_dict = self.get_parameter("aruco_dict").value
        self.frame_id = self.get_parameter("frame_id").value
        self.publicar_debug = self.get_parameter("publicar_debug").value

        self.params = pc.ParametrosPercepcion(
            n=n, cell_size=cell, usar_aruco=usar_aruco, aruco_dict=aruco_dict,
            aruco_off=self.get_parameter("aruco_off").value,
        )
        self.detector = pc.crear_detector_aruco(self.params) if usar_aruco else None
        self.bridge = CvBridge()

        self.sub = self.create_subscription(
            Image, "/camera/image_raw", self.cb_imagen, 10)
        self.pub_pos = self.create_publisher(PointStamped, "/ball_position", 10)
        self.pub_dbg = (self.create_publisher(Image, "/perception/debug_image", 5)
                        if self.publicar_debug else None)

        self.n_ok = 0
        self.n_total = 0
        # Ultima homografia valida (ArUco completo). Durante inclinaciones del
        # tablero algun marcador sale de cuadro un instante y la homografia se
        # pierde, pero la esfera (por color) se sigue viendo. Reutilizar la
        # ultima homografia buena durante unos pocos cuadros evita cortes en
        # /ball_position que, en lazo cerrado, dejaban al control sin medicion
        # y lanzaban la esfera. La homografia cambia despacio al inclinarse,
        # asi que reusarla brevemente apenas introduce error.
        self.H_ultima = None
        self.H_edad = 0
        self.H_edad_max = 15  # cuadros (a 20 FPS, ~0.75 s)
        self.get_logger().info(
            f"ball_detection_node listo (n={n}, celda={cell} m, "
            f"ArUco={'si' if usar_aruco else 'no'})")

    def cb_imagen(self, msg: Image):
        self.n_total += 1
        img = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        res = pc.procesar_cuadro(img, self.params, self.detector)

        # Cache de homografia: si este cuadro dio una homografia valida, la
        # guardamos; si no, reutilizamos la ultima buena mientras no sea
        # demasiado vieja y la esfera siga detectandose por color.
        if res.homografia is not None:
            self.H_ultima = res.homografia
            self.H_edad = 0
        elif (self.H_ultima is not None and self.H_edad < self.H_edad_max
              and res.esfera_pixel is not None):
            self.H_edad += 1
            xy = pc.pixel_a_tablero(res.esfera_pixel, self.H_ultima)
            res.esfera_tablero = xy
            res.esfera_celda = pc.tablero_a_celda(xy, self.params)
            res.homografia = self.H_ultima
            res.ok = True

        if res.ok:
            self.n_ok += 1
            punto = PointStamped()
            punto.header = msg.header
            punto.header.frame_id = self.frame_id
            punto.point.x = res.esfera_tablero[0]
            punto.point.y = res.esfera_tablero[1]
            punto.point.z = 0.0
            self.pub_pos.publish(punto)
        else:
            motivo = []
            if res.homografia is None:
                motivo.append("sin homografia (ArUco incompleto)")
            if res.esfera_pixel is None:
                motivo.append("esfera no detectada")
            self.get_logger().warn(
                "Cuadro sin estimacion: " + ", ".join(motivo),
                throttle_duration_sec=2.0)

        if self.pub_dbg is not None:
            self.pub_dbg.publish(self.bridge.cv2_to_imgmsg(
                self._dibujar_debug(img, res), encoding="bgr8"))

    def _dibujar_debug(self, img, res):
        import cv2
        salida = img.copy()
        for mid, (u, v) in res.aruco_detectados.items():
            cv2.circle(salida, (int(u), int(v)), 4, (255, 0, 0), -1)
            cv2.putText(salida, str(mid), (int(u) + 5, int(v)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 0, 0), 1)
        if res.esfera_pixel is not None:
            u, v = res.esfera_pixel
            cv2.circle(salida, (int(u), int(v)), 6, (0, 255, 0), 2)
            if res.esfera_celda is not None:
                cv2.putText(salida, f"celda {res.esfera_celda}",
                            (int(u) + 8, int(v)), cv2.FONT_HERSHEY_SIMPLEX,
                            0.4, (0, 255, 0), 1)
        return salida


def main(args=None):
    rclpy.init(args=args)
    nodo = BallDetectionNode()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
