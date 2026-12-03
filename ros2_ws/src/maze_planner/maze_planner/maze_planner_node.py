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
    map_file    str        archivo de mapa (ver planner_core.cargar_mapa). Vacio
                           = laberinto 7x7 de las Etapas 0 a 6.
    start_cell  [int,int]  celda de inicio (fila, columna). [-1,-1] = la S del mapa.
    goal_cell   [int,int]  celda de meta   (fila, columna). [-1,-1] = la G del mapa.
    cell_size   float      tamano de celda en m. <= 0 = el del mapa (0.040 en el
                           7x7; el archivo de mapa puede fijar otro).
    frame_id    str        marco de las coordenadas (por defecto "tablero").

Los parametros start_cell y goal_cell permiten probar distintas posiciones de
inicio y destino, como pide el plan. Si no hay ruta, el nodo lo informa sin
fallar. Con map_file el mismo nodo planifica sobre laberintos mas grandes
(por ejemplo el 31x31 de la Etapa 0).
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

        self.declare_parameter("map_file", "")
        self.declare_parameter("start_cell", [-1, -1])
        self.declare_parameter("goal_cell", [-1, -1])
        self.declare_parameter("cell_size", -1.0)
        self.declare_parameter("frame_id", "tablero")

        self.frame_id = self.get_parameter("frame_id").value
        map_file = self.get_parameter("map_file").value
        cell_param = float(self.get_parameter("cell_size").value)
        if map_file:
            self.lab = pc.cargar_mapa(
                map_file, cell_param if cell_param > 0 else None)
        else:
            self.lab = pc.Laberinto(
                pc.MAZE, cell_param if cell_param > 0 else pc.CELL_SIZE)
        self.cell_size = self.lab.cell_size
        self.get_logger().info(
            f"Mapa {self.lab.n}x{self.lab.n} "
            f"({map_file or '7x7 por defecto'}), celda {self.cell_size} m, "
            f"S={self.lab.start} G={self.lab.goal}")

        latched = _qos_latched()
        self.pub_map = self.create_publisher(OccupancyGrid, "/maze/map", latched)
        self.pub_path = self.create_publisher(Path, "/maze/path", latched)
        self.srv = self.create_service(Trigger, "/maze/replan", self.cb_replan)

        self.pub_map.publish(self._construir_occupancy_grid())
        self._planificar_y_publicar()

    # ------------------------------------------------------------------
    def _celda_param(self, nombre, por_defecto):
        v = self.get_parameter(nombre).value
        celda = (int(v[0]), int(v[1]))
        return por_defecto if celda[0] < 0 or celda[1] < 0 else celda

    def _planificar_y_publicar(self) -> bool:
        inicio = self._celda_param("start_cell", self.lab.start)
        meta = self._celda_param("goal_cell", self.lab.goal)
        ruta = self.lab.astar(inicio, meta)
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
            x, y = self.lab.celda_a_tablero(celda)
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
        n = self.lab.n
        grid.info.resolution = float(self.cell_size)
        grid.info.width = n
        grid.info.height = n
        # El origen del grid (esquina inferior izquierda) en el marco del
        # tablero. La celda (r=n-1, c=0) es la esquina inferior izquierda.
        x0, y0 = self.lab.celda_a_tablero((n - 1, 0))
        grid.info.origin.position.x = float(x0 - self.cell_size / 2.0)
        grid.info.origin.position.y = float(y0 - self.cell_size / 2.0)
        grid.info.origin.orientation.w = 1.0
        # OccupancyGrid: fila 0 es la de menor y. Nuestra fila 0 (r=0) es la de
        # mayor y, asi que invertimos el orden de filas al volcar.
        datos = []
        for r in range(n - 1, -1, -1):
            for c in range(n):
                datos.append(100 if self.lab.grid[r][c] == 1 else 0)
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
