"""Nodo del planificador A* (Etapa 3).

Calcula la ruta de la esfera por el laberinto con A* y la publica como
nav_msgs/Path en el marco del tablero (el mismo que usan la percepcion y el
modelo de Gazebo). Tambien publica el mapa logico como nav_msgs/OccupancyGrid.

Topicos:
    pub  /maze/map    nav_msgs/OccupancyGrid   mapa del laberinto (latched)
    pub  /maze/path   nav_msgs/Path            ruta planificada (latched)

Servicio:
    /maze/replan      std_srvs/Trigger         recalcula la ruta y la publica

Parametros:
    start_cell  [int,int]  celda de inicio (fila, columna). Por defecto, S.
    goal_cell   [int,int]  celda de meta   (fila, columna). Por defecto, G.
    cell_size   float      tamano de celda en m (debe coincidir con el modelo).
    frame_id    str        marco de las coordenadas (por defecto "tablero").

Los parametros start_cell y goal_cell permiten probar distintas posiciones de
inicio y destino, como pide el plan. Si no hay ruta, el nodo lo informa sin
fallar.
"""

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from std_srvs.srv import Trigger

from maze_planner import planner_core as pc


def _qos_latched() -> QoSProfile:
    """QoS 'latched': el ultimo mensaje se entrega a suscriptores tardios,
    para que RViz reciba mapa y ruta aunque se conecte despues."""
    return QoSProfile(
        depth=1,
        reliability=QoSReliabilityPolicy.RELIABLE,
        durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
    )


class MazePlannerNode(Node):
    def __init__(self):
        super().__init__("maze_planner_node")

        self.declare_parameter("start_cell", list(pc.START))
        self.declare_parameter("goal_cell", list(pc.GOAL))
        self.declare_parameter("cell_size", pc.CELL_SIZE)
        self.declare_parameter("frame_id", "tablero")

        self.frame_id = self.get_parameter("frame_id").value
        self.cell_size = self.get_parameter("cell_size").value

        latched = _qos_latched()
        self.pub_map = self.create_publisher(OccupancyGrid, "/maze/map", latched)
        self.pub_path = self.create_publisher(Path, "/maze/path", latched)
        self.srv = self.create_service(Trigger, "/maze/replan", self.cb_replan)

        self.pub_map.publish(self._construir_occupancy_grid())
        self._planificar_y_publicar()

    # ------------------------------------------------------------------
    def _celda_param(self, nombre):
        v = self.get_parameter(nombre).value
        return (int(v[0]), int(v[1]))

    def _planificar_y_publicar(self) -> bool:
        inicio = self._celda_param("start_cell")
        meta = self._celda_param("goal_cell")
        ruta = pc.astar(inicio, meta)
        if ruta is None:
            self.get_logger().warn(
                f"Sin ruta de {inicio} a {meta} (meta bloqueada o inalcanzable)")
            # Publicar un Path vacio para que los consumidores lo sepan.
            self.pub_path.publish(self._path_vacio())
            return False
        self.pub_path.publish(self._construir_path(ruta))
        self.get_logger().info(
            f"Ruta publicada: {len(ruta)} celdas, {len(ruta) - 1} pasos, "
            f"de {inicio} a {meta}")
        return True

    def _construir_path(self, ruta) -> Path:
        msg = Path()
        msg.header.frame_id = self.frame_id
        msg.header.stamp = self.get_clock().now().to_msg()
        for celda in ruta:
            x, y = pc.celda_a_tablero(celda, pc.N, self.cell_size)
            pose = PoseStamped()
            pose.header = msg.header
            pose.pose.position.x = float(x)
            pose.pose.position.y = float(y)
            pose.pose.position.z = 0.0
            pose.pose.orientation.w = 1.0
            msg.poses.append(pose)
        return msg

    def _path_vacio(self) -> Path:
        msg = Path()
        msg.header.frame_id = self.frame_id
        msg.header.stamp = self.get_clock().now().to_msg()
        return msg

    def _construir_occupancy_grid(self) -> OccupancyGrid:
        grid = OccupancyGrid()
        grid.header.frame_id = self.frame_id
        grid.header.stamp = self.get_clock().now().to_msg()
        grid.info.resolution = float(self.cell_size)
        grid.info.width = len(pc.MAZE[0])
        grid.info.height = pc.N
        # El origen del grid (esquina inferior izquierda) en el marco del
        # tablero. La celda (r=N-1, c=0) es la esquina inferior izquierda.
        x0, y0 = pc.celda_a_tablero((pc.N - 1, 0), pc.N, self.cell_size)
        grid.info.origin.position.x = float(x0 - self.cell_size / 2.0)
        grid.info.origin.position.y = float(y0 - self.cell_size / 2.0)
        grid.info.origin.orientation.w = 1.0
        # OccupancyGrid: fila 0 es la de menor y. Nuestra fila 0 (r=0) es la de
        # mayor y, asi que invertimos el orden de filas al volcar.
        datos = []
        for r in range(pc.N - 1, -1, -1):
            for c in range(len(pc.MAZE[0])):
                datos.append(100 if pc.MAZE[r][c] == 1 else 0)
        grid.data = datos
        return grid

    def cb_replan(self, request, response):
        ok = self._planificar_y_publicar()
        response.success = ok
        response.message = ("Ruta replanificada y publicada" if ok
                            else "No existe ruta para las celdas dadas")
        return response


def main(args=None):
    rclpy.init(args=args)
    nodo = MazePlannerNode()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
