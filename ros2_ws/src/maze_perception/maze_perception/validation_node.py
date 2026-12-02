"""Nodo de validacion de la percepcion (Etapa 2).

Compara la posicion estimada por vision (/ball_position) con la posicion real
de la esfera en Gazebo (/ball/ground_truth) y registra el error. No interviene
en el control: su unico papel es medir la calidad de la percepcion, como pide
el plan del proyecto.

Topicos:
    sub  /ball_position        geometry_msgs/PointStamped   (estimacion vision)
    sub  /ball/ground_truth    geometry_msgs/PointStamped   (real, Gazebo)
    pub  /perception/error     geometry_msgs/PointStamped   (ex, ey, |e|)

Al cerrar, escribe un CSV con t, x_real, y_real, x_est, y_est, error.
"""

import csv
import math
from pathlib import Path

import rclpy
from geometry_msgs.msg import PointStamped, PoseStamped
from rclpy.node import Node


class ValidationNode(Node):
    def __init__(self):
        super().__init__("simulation_validation_node")

        self.declare_parameter("csv_path", "datos/etapa2_validacion.csv")
        csv_rel = self.get_parameter("csv_path").value
        # Si la ruta es relativa, anclarla a la raiz del repo (MAZE_REPO) o,
        # en su defecto, al directorio de trabajo actual.
        import os
        if os.path.isabs(csv_rel):
            self.csv_path = Path(csv_rel)
        else:
            raiz = os.environ.get("MAZE_REPO", os.getcwd())
            self.csv_path = Path(raiz) / csv_rel

        self.ultima_real = None
        self.registros = []

        self.sub_est = self.create_subscription(
            PointStamped, "/ball_position", self.cb_estimada, 10)
        # El ground truth llega como PoseStamped (puente gz.msgs.Pose).
        self.sub_real = self.create_subscription(
            PoseStamped, "/ball/ground_truth", self.cb_real, 10)
        self.pub_err = self.create_publisher(
            PointStamped, "/perception/error", 10)

        self.get_logger().info("simulation_validation_node listo")

    def cb_real(self, msg: PoseStamped):
        # Guardamos solo la posicion (x, y); la z y la orientacion no se usan.
        p = PointStamped()
        p.header = msg.header
        p.point.x = msg.pose.position.x
        p.point.y = msg.pose.position.y
        p.point.z = msg.pose.position.z
        self.ultima_real = p

    def cb_estimada(self, msg: PointStamped):
        if self.ultima_real is None:
            return
        ex = msg.point.x - self.ultima_real.point.x
        ey = msg.point.y - self.ultima_real.point.y
        err = math.hypot(ex, ey)

        salida = PointStamped()
        salida.header = msg.header
        salida.point.x = ex
        salida.point.y = ey
        salida.point.z = err
        self.pub_err.publish(salida)

        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.registros.append((
            t,
            self.ultima_real.point.x, self.ultima_real.point.y,
            msg.point.x, msg.point.y, err,
        ))

        if len(self.registros) % 20 == 0:
            errores = [r[5] for r in self.registros]
            self.get_logger().info(
                f"muestras={len(errores)}  error medio={sum(errores)/len(errores)*1000:.2f} mm  "
                f"max={max(errores)*1000:.2f} mm")
            # Guardado periodico: asi el CSV no depende de capturar la senal
            # de cierre, que al lanzar con `ros2 launch` no siempre llega.
            self.guardar_csv(silencioso=True)

    def guardar_csv(self, silencioso=False):
        if not self.registros:
            return
        self.csv_path.parent.mkdir(parents=True, exist_ok=True)
        with open(self.csv_path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t", "x_real", "y_real", "x_est", "y_est", "error_m"])
            w.writerows(self.registros)
        if not silencioso:
            errores = [r[5] for r in self.registros]
            self.get_logger().info(
                f"CSV guardado en {self.csv_path} ({len(self.registros)} muestras). "
                f"Error medio={sum(errores)/len(errores)*1000:.2f} mm, "
                f"max={max(errores)*1000:.2f} mm")


def main(args=None):
    rclpy.init(args=args)
    nodo = ValidationNode()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.guardar_csv()
        nodo.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
